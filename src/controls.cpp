#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "main.h"
#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"

#include "lemlib/selector.hpp"

#include "autons.hpp"
#include "controls.hpp"
#include "macros.hpp"
#include "pidtuner.hpp"
#include "robot-config.hpp"
#include "runlog.hpp"
#include "subsystems.hpp"

using namespace subsystems;

namespace {

// When the drive switches from coast to brake, as in the Blocks project's
// "when driver control: wait 90s, set drive stopping to brake" (driver period
// is 105s, so this is the last 15s, for parking/holding position)
constexpr int BRAKE_AFTER_MS = 90000;

// Edge detection kept here rather than get_digital_new_press(): PROS tracks
// "new press" per controller, so any second reader of the buttons would steal
// presses from this loop
struct Button {
    pros::controller_digital_e_t id;
    bool now = false;
    bool before = false;

    void update() {
        before = now;
        now = master.get_digital(id);
    }
    bool pressed() const { return now && !before; }
    bool released() const { return !now && before; }
};

Button L1{pros::E_CONTROLLER_DIGITAL_L1}, L2{pros::E_CONTROLLER_DIGITAL_L2};
Button R1{pros::E_CONTROLLER_DIGITAL_R1}, R2{pros::E_CONTROLLER_DIGITAL_R2};
Button A{pros::E_CONTROLLER_DIGITAL_A}, B{pros::E_CONTROLLER_DIGITAL_B};
Button X{pros::E_CONTROLLER_DIGITAL_X}, Y{pros::E_CONTROLLER_DIGITAL_Y};
Button UP{pros::E_CONTROLLER_DIGITAL_UP}, DOWN{pros::E_CONTROLLER_DIGITAL_DOWN};
Button LEFT{pros::E_CONTROLLER_DIGITAL_LEFT}, RIGHT{pros::E_CONTROLLER_DIGITAL_RIGHT};

Button* const ALL[] = {&L1, &L2, &R1, &R2, &A, &B, &X, &Y, &UP, &DOWN, &LEFT, &RIGHT};

// Anti-tip: the higher the lift, the lower the drive's top speed. Full speed up to
// ANTI_TIP_FROM_DEG (R2's level 3), then evenly down to ANTI_TIP_MIN_SCALE at ANTI_TIP_TO_DEG
// (level 5) and above. It scales the sticks, so steering and slow driving feel the same
constexpr double ANTI_TIP_FROM_DEG = 900; // level 3's old height (R2's went to 950, 2026-12-01; this stays at 900)
constexpr double ANTI_TIP_TO_DEG = CASCADE_ALLIANCE[4];   // 1200: level 5
constexpr double ANTI_TIP_MIN_SCALE = 0.5;                // top speed with the lift that high or higher

double antiTipScale() {
    const double lift = cascade.get_position();
    if (!std::isfinite(lift) || lift <= ANTI_TIP_FROM_DEG) return 1.0;
    const double t = std::min(1.0, (lift - ANTI_TIP_FROM_DEG) / (ANTI_TIP_TO_DEG - ANTI_TIP_FROM_DEG));
    return 1.0 - t * (1.0 - ANTI_TIP_MIN_SCALE);
}

// DRIVE RECORDER (2026-12-06, "can I do the right push on the driver and you see what it looks like and replicate"):
// while either drive stick is off centre, one [drv] line every DRIVE_RECORD_MS: ms, pose, both sticks, both sides'
// rpm and mV, claw sensor mm. Off the field only. Switch it off again afterwards: it floods the terminal while driving
constexpr bool DRIVE_RECORD = true;
constexpr std::uint32_t DRIVE_RECORD_MS = 50;
void driveRecord(int leftY, int rightY) {
    static std::uint32_t lastAt = 0;
    if (!DRIVE_RECORD || pros::competition::is_connected()) return;
    if (std::abs(leftY) < 5 && std::abs(rightY) < 5) return;
    const std::uint32_t now = pros::millis();
    if (now - lastAt < DRIVE_RECORD_MS) return;
    lastAt = now;
    const lemlib::Pose p = chassis.getPose();
    std::printf("[drv] %lu x=%.2f y=%.2f th=%.1f stickL=%d stickR=%d rpmL=%.0f rpmR=%.0f mvL=%.0f mvR=%.0f claw=%d\n",
                static_cast<unsigned long>(now), p.x, p.y, p.theta, leftY, rightY, leftMotors.get_actual_velocity(),
                rightMotors.get_actual_velocity(), leftMotors.get_voltage(), rightMotors.get_voltage(),
                static_cast<int>(clawSensor.get_distance()));
}

// tank drive: left stick = left side, right stick = right side (Blocks used split arcade)
void drive() {
    const int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    const int rightY = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

    // the PID tab's test move drives the motors itself; chassis.tank writes
    // them on every call, even 0 at centred sticks, so it must stay hands off
    if (pidtuner::isRunning()) return;

    // anti-tip: lower top speed with the lift up
    const double scale = antiTipScale();
    driveRecord(leftY, rightY);
    chassis.tank(static_cast<int>(leftY * scale), static_cast<int>(rightY * scale));
}

void intakeControls(bool dpadFree) {
    // D-pad RIGHT intakes, LEFT outtakes (moved from L1/L2). Hold to run, stop on release. Writes
    // nothing while they are untouched, so it does not stomp a macro that is using rollerMain
    if (dpadFree && RIGHT.now) {
        intake(100);
    } else if (dpadFree && LEFT.now) {
        intake(-100);
    } else if (RIGHT.released() || LEFT.released()) {
        intakeStop();
    }
}

// The claw. Hold L1: the claw opens and motors 14 and 16 spin in. Once the claw's sensor sees
// something within CLAW_CATCH_MM (10 cm), the claw closes and the motors keep intaking for
// CLAW_INTAKE_AFTER_MS more, then stop (even with L1 still held, or let go meanwhile). Letting go of
// L1 before it catches anything closes it and stops them straight away
// CLAW_CATCH_MM, CLAW_IGNORE_MS and CLAW_INTAKE_AFTER_MS are in subsystems.hpp (autons grab the same way)
enum class Claw { Idle, Grabbing, Caught } claw = Claw::Idle;
std::uint32_t clawOpenedAt = 0;
// (2026-12-06) L1's catch stops motors 14 and 16 the moment the claw closes, instead of CLAW_INTAKE_AFTER_MS (2 s)
// later. Driver control only: the autons keep their 2 s. false = as before
constexpr bool L1_STOP_INTAKE_ON_CATCH = true;
std::uint32_t xMotorsStopAt = 0; // millis() to stop motors 14 and 16 at; 0 = no timer
// L1's grab, measured (2026-12-04, for pin 5): where the press was and the closest the sensor read while held
lemlib::Pose l1From(0, 0, 0);
std::int32_t l1MinMm = 9999;


void clawClose() {
    setClaw(false);
    xMotors.brake();
}

void clawControls() {
    if (L1.pressed()) {
        xMotorsStopAt = 0; // a new grab cancels a timer left from the last one
        setClaw(true);
        xMotors.move_velocity(rpm(100));
        claw = Claw::Grabbing;
        clawOpenedAt = pros::millis();
        l1From = chassis.getPose();
        l1MinMm = 9999;
        std::printf("[claw] open (sensor reads %d mm now, closes at %d mm) x=%.2f y=%.2f theta=%.1f\n",
                    static_cast<int>(clawSensor.get_distance()), static_cast<int>(CLAW_CATCH_MM), l1From.x, l1From.y,
                    l1From.theta);
    }
    if (claw == Claw::Grabbing && pros::millis() - clawOpenedAt >= CLAW_IGNORE_MS &&
        clawSensor.get_distance() > 0 && clawSensor.get_distance() <= CLAW_CATCH_MM) {
        const lemlib::Pose p = chassis.getPose();
        std::printf("[claw] caught (%d mm): close; moved %.2f in since the press, x=%.2f y=%.2f "
                    "theta=%.1f, %d ms\n", static_cast<int>(clawSensor.get_distance()), p.distance(l1From), p.x, p.y,
                    p.theta, static_cast<int>(pros::millis() - clawOpenedAt));
        setClaw(false); // caught something: close
        if (L1_STOP_INTAKE_ON_CATCH) xMotors.brake(); // (2026-12-06) intake stops as the claw closes
        else xMotorsStopAt = pros::millis() + CLAW_INTAKE_AFTER_MS; // keep intaking a moment
        claw = Claw::Caught;
    }
    if (xMotorsStopAt != 0 && pros::millis() >= xMotorsStopAt) {
        xMotors.brake();
        xMotorsStopAt = 0;
    }
    if (L1.now) {
        const std::int32_t mm = clawSensor.get_distance();
        if (mm > 0 && mm < l1MinMm) l1MinMm = mm;
    }
    if (L1.released()) {
        const lemlib::Pose p = chassis.getPose();
        std::printf("[claw] L1 let go (%s): moved %.2f in since the press, x=%.2f y=%.2f theta=%.1f, sensor %d mm, "
                    "closest %d mm, held %d ms\n", claw == Claw::Grabbing ? "nothing caught" : "after the catch",
                    p.distance(l1From), p.x, p.y, p.theta, static_cast<int>(clawSensor.get_distance()),
                    static_cast<int>(l1MinMm), static_cast<int>(pros::millis() - clawOpenedAt));
        if (claw == Claw::Grabbing) clawClose(); // let go before it caught anything
        claw = Claw::Idle;
    }

}

// Y sends the roller to its position through here. When it cancels a macro that is
// moving the roller (a stow mid-push), that macro stops the motor on its way out, which would
// wipe out a move sent the same tick; so the move waits until the macro has let go (a few ms).
// A move still waiting after 300 ms is dropped rather than fight whatever started since
constexpr std::uint32_t ROLLER_PENDING_MS = 300;
double pendingRoller = 0;
std::uint32_t pendingRollerAt = 0; // 0 = nothing waiting

void sendRoller(double target) {
    pendingRoller = target;
    pendingRollerAt = std::max<std::uint32_t>(1, pros::millis());
}

void applyPendingRoller() {
    if (pendingRollerAt == 0) return;
    if (pros::millis() - pendingRollerAt > ROLLER_PENDING_MS) {
        std::printf("[roller] move to %.0f dropped: a macro was still running\n", pendingRoller);
        pendingRollerAt = 0;
    } else if (!macros::isBusy()) {
        rollerTurn.move_absolute(pendingRoller, rpm(ROLLER_SPEED_PCT));
        pendingRollerAt = 0;
    }
}

// "Already at Y": where the roller was last sent OR where it physically is (within
// ROLLER_AT_DEG), so it still counts after something else last moved it close by, e.g.
// R1's L4 score leaving it at 600
constexpr double ROLLER_AT_DEG = 25;

// Y and LEFT: a press sends the roller to the button's position and starts intaking; holding
// on, once the roller is there, watches the distance sensor, and something within
// the button's distance (Y_PICKUP_MM / LEFT_PICKUP_MM) runs PickUp (which keeps intaking), once per hold. Letting go first stops the intake
struct PickupHold {
    const char* name;
    double rollerTo;
    int pickupMm;
    macros::Macro pickup; // what runs when the sensor fires
    bool watching = false;
    int closeTicks = 0;
    std::uint32_t reportAt = 0; // 0 = nothing to report

    // now: move the roller straight away (B's reset is running and won't touch it until it ends,
    // which would make the usual wait-for-macros move time out)
    void start(bool now = false) {
        // debugging "doesn't go all the way up": where the roller starts, and (in update) where it got to
        std::printf("[%s] press: roller at %.0f, going to %.0f\n", name, rollerTurn.get_position(), rollerTo);
        reportAt = std::max<std::uint32_t>(1, pros::millis() + 1500);
        if (now) rollerTurn.move_absolute(rollerTo, rpm(ROLLER_SPEED_PCT));
        else sendRoller(rollerTo);
        intake(100);
        watching = true;
        closeTicks = 0;
    }

    void update(bool held) {
        if (reportAt != 0 && pros::millis() >= reportAt) {
            reportAt = 0;
            std::printf("[%s] 1.5 s later: roller at %.0f (target %.0f), %d mA of %d, %.0f C\n", name,
                        rollerTurn.get_position(), rollerTurn.get_target_position(), rollerTurn.get_current_draw(),
                        ROLLER_CURRENT_LIMIT_MA, rollerTurn.get_temperature());
        }
        if (watching && !held) {
            watching = false;
            intakeStop(); // let go before anything came close
        }
        // only once the roller has got there: before that, a sensor reading would start PickUp,
        // which would swallow the roller move (it waits for macros to finish)
        if (!watching || std::fabs(rollerTurn.get_position() - rollerTo) >= ROLLER_AT_DEG) return;
        // 3 readings in a row (30 ms), so one noisy reading can't fire it. 0 = no reading
        const int mm = distanceSensor.get_distance();
        closeTicks = (mm > 0 && mm <= pickupMm) ? closeTicks + 1 : 0;
        if (closeTicks >= 3) {
            std::printf("[%s] distance %d mm: PickUp\n", name, mm); // once per hold
            watching = false;
            macros::request(pickup, true);
        }
    }
};
PickupHold yHold{"Y", ROLLER_Y, Y_PICKUP_MM, macros::Macro::PickUpY}; // ends at alliance L1, then L2
PickupHold leftHold{"LEFT", ROLLER_LEFT, LEFT_PICKUP_MM, macros::Macro::PickUp};

// driver skills (the Skills tab's DRIVER button, routine DRIVER_SKILLS_ROUTINE): each UP press lifts the lift this
// much from where it is, instead of moving it while UP is held (2026-12-03)
constexpr int DRIVER_SKILLS_ROUTINE = 102;
constexpr double DRIVER_SKILLS_UP_DEG = 400;

// Y (2026-12-03): the lift to the preload's score height, the one skills() lifts to on the way to its first goal
// (TO_GOAL_LIFT_DEG in src/auton/skillsNumbers.hpp: change both together). Always that height: no stepping like R2
constexpr double Y_PRELOAD_LIFT_DEG = 500; // (300, the preload's auton height, before 2026-12-04: B leaves it at 295)

void cascadeControls(bool dpadFree) {
    if (Y.pressed() && !A.now) { // A+Y is the test runs' stop
        // (2026-12-04) the lift to 300, and R2's next press starts again from its first height (its count carried
        // on across Y: R2, Y, R2 went to the next alliance level). No macro cancel
        std::printf("[Y] press: lift at %.0f -> %.0f\n", cascade.get_position(), Y_PRELOAD_LIFT_DEG);
        cascade.move_absolute(Y_PRELOAD_LIFT_DEG, rpm(100));
        macros::resetHeight();
    }
    const bool driverSkills = lemlib::selector::auton == DRIVER_SKILLS_ROUTINE;
    if (driverSkills && dpadFree && UP.pressed()) {
        macros::cancel();
        cascade.move_relative(DRIVER_SKILLS_UP_DEG, rpm(100));
    }
    const bool up = dpadFree && UP.now && !driverSkills;
    const bool down = dpadFree && DOWN.now;
    const bool grabbed = dpadFree && (UP.pressed() || DOWN.pressed());
    const bool letGo = dpadFree && ((UP.released() && !driverSkills) || DOWN.released());

    // the driver grabbing the cascade always beats a macro
    if (grabbed) macros::cancel();


    // UP also does X's deploy: roller out to its deployed position, rollerMain in at 40%.
    // With the cascade up and the roller already out (at X or higher), the roller holds where it is
    if (dpadFree && UP.pressed()) {
        rollerMainFor(40, ROLLER_SPIN_MS); // stops by itself after 2 s
        if (!rollerStaysPut()) rollerTurn.move_absolute(ROLLER_DEPLOYED_DRIVER, rpm(ROLLER_SPEED_PCT));
        macros::setXDeploysNext(false); // keeps X in step: its next press stows
    }

    if (up) {
        cascade.move_velocity(rpm(100)); // no top limit: the driver stops it
    } else if (down) {
        cascade.move_velocity(-rpm(CASCADE_DOWN_PCT)); // no bottom limit either: the driver stops it
    } else if (letGo) {
        cascade.brake();
    }
}

// R1's lift-down speed when driving, percent (the autons use 100)
constexpr int R1_PLACE_DOWN_PCT = 80;
// R1 at R2's level 1 alliance height (within R1_LEVEL1_WITHIN_DEG of it): the auton's soft score speed (2026-12-04)
constexpr int R1_LEVEL1_DOWN_PCT = 50;
constexpr double R1_LEVEL1_WITHIN_DEG = 60;
// B in driver control: after finding the bottom, the lift goes this far above CASCADE_LOAD (90), driver only; the
// autons' B reset still goes to CASCADE_LOAD (2026-12-01; 50, 100, then 140 first: not high enough). 160: up to 250
constexpr double B_LIFT_EXTRA_DEG = subsystems::DRIVER_B_EXTRA_DEG; // (the number is in subsystems.hpp since 2026-12-05) // (160 before 2026-12-04: B went to 250; 195, 200, 205, 215, 225, 235 tried; 2026-12-05: 215, then 15 less)
// R1's outtake after letting go, percent: 0 = none, only the 0.3 s wait (2026-11-30, to try in driver control whether
// the outtake does anything; 100 before)
constexpr int R1_PLACE_OUTTAKE_PCT = 0;
constexpr int R1_PLACE_AFTER_MS = 300; // the wait after letting go (the auton sets its own)

// L2's grab, measured (2026-12-04, for pin 5's auton grab): the press prints the pose and the claw sensor, the
// release prints them again with how far the robot went while L2 was held and the closest the sensor read. One line
// each, no printing while held
lemlib::Pose l2From(0, 0, 0);
std::int32_t l2MinMm = 9999;
void l2GrabLog() {
    const std::int32_t mm = clawSensor.get_distance();
    if (L2.pressed()) {
        l2From = chassis.getPose();
        l2MinMm = mm > 0 ? mm : 9999;
        std::printf("[L2] press x=%.2f y=%.2f theta=%.1f sensor=%d mm\n", l2From.x, l2From.y, l2From.theta,
                    static_cast<int>(mm));
    } else if (L2.now) {
        if (mm > 0 && mm < l2MinMm) l2MinMm = mm;
    } else if (L2.released()) {
        const lemlib::Pose p = chassis.getPose();
        std::printf("[L2] release x=%.2f y=%.2f theta=%.1f sensor=%d mm, moved %.2f in while held, closest %d mm\n",
                    p.x, p.y, p.theta, static_cast<int>(mm), p.distance(l2From), static_cast<int>(l2MinMm));
    }
}

void macroControls(bool dpadFree) {
    // R1: lift down onto the pin/cup, then open the claw (the Unload macro is off the buttons now)
    if (R1.pressed()) {
        // (2026-12-04) at R2's level 1 alliance height the lift comes down softer, as the auton's level 1 score
        // (pin 1's, scoreSoft: SOFT_PLACE_DOWN_PCT 50 in src/auton/common.hpp)
        const bool level1 = std::fabs(cascade.get_position() - (subsystems::CASCADE_ALLIANCE[0] +
                                                                subsystems::DRIVER_ALLIANCE_EXTRA_DEG)) <=
                            R1_LEVEL1_WITHIN_DEG;
        std::printf("[R1] lift at %.0f: %s score\n", cascade.get_position(), level1 ? "level 1, soft" : "normal");
        macros::setPlaceDownPercent(level1 ? R1_LEVEL1_DOWN_PCT : R1_PLACE_DOWN_PCT);
        macros::setPlaceFloorDeg(macros::NO_PLACE_FLOOR); // the driver's R1 goes all the way down if it must
        macros::setPlaceClassic(false);
        macros::setPlaceOuttakePercent(R1_PLACE_OUTTAKE_PCT);
        macros::setPlaceAfterMs(R1_PLACE_AFTER_MS);
        macros::request(macros::Macro::PlaceRelease);
    }
    // R2 cuts in on a running R2 (so quick presses step straight up), but not on other macros
    if (R2.pressed()) {
        macros::request(macros::Macro::CycleHeight, macros::isRunning(macros::Macro::CycleHeight));
    }
    // L2 held: motors 14 and 16 intake (spin in, the way L1 grabs), and the press closes the claw.
    // X held: they outtake (spin out), and the press opens the claw.
    // (L2 was the claw toggle; Y, the old roller toggle / pickup, and X's roller toggle are off the buttons)
    if (L2.pressed()) setClaw(false);
    l2GrabLog();
    if (X.pressed()) setClaw(true);
    if (L2.now) xMotors.move_velocity(rpm(100));
    else if (X.now) xMotors.move_velocity(-rpm(100));
    else if (L2.released() || X.released()) xMotors.brake();
    // resets win over whatever is running: they are the "get me out of this" buttons
    // (B in driver control leaves the lift B_LIFT_EXTRA_DEG above the auton's loading height, 2026-12-01)
    if (B.pressed() && !A.now) { // A+B is the test run
        macros::setResetLiftDeg(subsystems::CASCADE_LOAD + B_LIFT_EXTRA_DEG);
        macros::request(macros::Macro::ResetAll, true);
    }
}

// A held 1 s swaps R2's cascade heights (alliance goal <-> neutral goal) and rumbles once.
// A tap does nothing (it used to toggle the roller to ROLLER_A_DRIVER). A+B is the test run
bool aUsed = false; // this A press was part of A+B, or a 1 s hold
std::uint32_t aDownAt = 0;
constexpr std::uint32_t A_HOLD_MS = 1000;

void rollerAControls() {
    if (A.pressed()) {
        aUsed = false;
        aDownAt = pros::millis();
    }
    if (A.now && B.now) aUsed = true; // A+B, even when the test run is blocked by field control

    // held 1 s (and not A+B): swap R2's heights between alliance and neutral goal, one rumble
    if (A.now && !aUsed && pros::millis() - aDownAt >= A_HOLD_MS) {
        aUsed = true;
        macros::toggleNeutralHeights();
        master.rumble(".");
    }
}

// CALIBRATION MARKS (Y, added 2026-11-23 for the tape pushes and hand turns): tap Y to print the pose and the
// raw sensors to the terminal (captured by `pros terminal --output FILE`) and show it on controller line 2;
// hold Y for CAL_ZERO_HOLD_MS to zero the pose and start a new set. Raw values are counted from the last zero,
// so wheel size and inertial scale can be worked out without trusting the config. Not under field control or
// a competition switch. Y was free (its old roller toggle was taken off the buttons)
constexpr std::uint32_t CAL_ZERO_HOLD_MS = 1000;
std::uint32_t yDownAt = 0;
bool yHoldDone = false;   // this press already zeroed
int calSet = 0, calMark = 0;
int calZeroTicks = 0;     // setPose again on the next tick, in case the odometry task wrote over the first
double calVert0 = 0, calHoriz0 = 0, calImu0 = 0;

// PATH RECORDING (added 2026-11-27): after a zero (hold Y), the pose is printed as a [PATH] line whenever the robot
// has been pushed PATH_STEP_IN or turned PATH_STEP_DEG since the last line, checked every PATH_CHECK_MS. Push the
// robot by hand along the route you want and the log holds the whole path; a tap of Y still prints a [MARK] for a
// spot where something happens. It stops when a test run starts, after PATH_MAX_MS, or under field control.
// Nothing prints while the robot stands still, and at most one line per PATH_CHECK_MS, so it cannot flood
constexpr float PATH_STEP_IN = 0.5f;
constexpr float PATH_STEP_DEG = 3.0f;
constexpr std::uint32_t PATH_CHECK_MS = 50;
constexpr std::uint32_t PATH_MAX_MS = 5 * 60 * 1000;
bool pathRecording = false;
std::uint32_t pathStartAt = 0, pathCheckedAt = 0;
float pathLastX = 0, pathLastY = 0, pathLastTheta = 0;
int pathPoints = 0;

void pathStop(const char* why) {
    if (!pathRecording) return;
    pathRecording = false;
    std::printf("[PATH] set=%d end points=%d (%s)\n", calSet, pathPoints, why);
}

// start recording from the pose the robot has now, without zeroing it (after a teaching run)
void pathStartHere() {
    const lemlib::Pose p = chassis.getPose();
    ++calSet;
    calMark = 0;
    pathRecording = true;
    pathStartAt = pathCheckedAt = pros::millis();
    pathLastX = p.x;
    pathLastY = p.y;
    pathLastTheta = p.theta;
    pathPoints = 0;
    std::printf("[PATH] set=%d start (not zeroed) x=%.2f y=%.2f theta=%.1f\n", calSet, p.x, p.y, p.theta);
}

void pathTick() {
    if (!pathRecording) return;
    const std::uint32_t now = pros::millis();
    if (now - pathStartAt > PATH_MAX_MS) return pathStop("time limit");
    if (now - pathCheckedAt < PATH_CHECK_MS) return;
    pathCheckedAt = now;
    const lemlib::Pose p = chassis.getPose();
    if (std::hypot(p.x - pathLastX, p.y - pathLastY) < PATH_STEP_IN && std::fabs(p.theta - pathLastTheta) < PATH_STEP_DEG)
        return;
    pathLastX = p.x;
    pathLastY = p.y;
    pathLastTheta = p.theta;
    pathPoints++;
    std::printf("[PATH] set=%d t=%lu x=%.2f y=%.2f theta=%.1f\n", calSet, static_cast<unsigned long>(now - pathStartAt),
                p.x, p.y, p.theta);
}

void calPrintMark() {
    const lemlib::Pose p = chassis.getPose();
    const double vert = verticalEncoder.get_position() / 100.0 - calVert0;   // centidegrees -> degrees
    const double horiz = horizontalEncoder.get_position() / 100.0 - calHoriz0;
    const double rot = imu.get_rotation() - calImu0;
    ++calMark;
    std::printf("[MARK] set=%d mark=%d x=%.3f y=%.3f theta=%.3f imu_deg=%.3f vert_deg=%.2f horiz_deg=%.2f\n",
                calSet, calMark, p.x, p.y, p.theta, rot, vert, horiz);
    char line[20];
    std::snprintf(line, sizeof(line), "%d.%d %.2f %.2f   ", calSet, calMark, p.x, p.y);
    master.set_text(2, 0, line);
}

void calZero() {
    chassis.setPose(0, 0, 0);
    calVert0 = verticalEncoder.get_position() / 100.0;
    calHoriz0 = horizontalEncoder.get_position() / 100.0;
    calImu0 = imu.get_rotation();
    ++calSet;
    calMark = 0;
    calZeroTicks = 1;
    std::printf("[MARK] set=%d zeroed\n", calSet);
    master.set_text(2, 0, "ZERO  recording   ");
    master.rumble(".");
    // a new path starts here, at (0, 0, 0)
    pathRecording = true;
    pathStartAt = pathCheckedAt = pros::millis();
    pathLastX = pathLastY = pathLastTheta = 0;
    pathPoints = 0;
    std::printf("[PATH] set=%d start\n", calSet);
}

void calControls() {
    if (calZeroTicks > 0 && --calZeroTicks == 0) chassis.setPose(0, 0, 0);
    if (pros::competition::is_connected()) return pathStop("field control");
    pathTick();
    // (2026-12-04) Y's marks and pose zeroing are off: every Y press (the lift to 300) printed a [MARK] too, and a
    // held Y would zero the pose. true = back on
    constexpr bool Y_CAL_MARKS = false;
    if (!Y_CAL_MARKS) return;
    if (Y.pressed()) {
        yDownAt = pros::millis();
        yHoldDone = false;
    }
    if (Y.now && !yHoldDone && pros::millis() - yDownAt >= CAL_ZERO_HOLD_MS) {
        yHoldDone = true;
        calZero();
    }
    if (Y.released() && !yHoldDone) calPrintMark();
}

// HEALTH line (2026-12-02): the battery and every motor's temperature, one line, in the log of every test (the test
// run, the spin test, the turn measurement, the bias test). A V5 motor cuts its own power as it heats (to a half at
// 55 C, a quarter at 60 C), so a hot motor makes the robot slow and one side hotter than the other makes it pull to
// that side; a low battery makes every move weaker. (The lift's are in it since a skills run's lift stopped moving
// 12 s in, 2026-12-02: every score after that started with the lift reading 0)
void printHealth(const char* when) {
    // built as one line and printed once (it was nine printfs): the run log on the SD card takes whole lines
    char line[320];
    int at = std::snprintf(line, sizeof(line), "[HEALTH] %s: battery %.0f%% %.2f V %.1f A %.0f C; drive left", when,
                           pros::battery::get_capacity(), pros::battery::get_voltage() / 1000.0,
                           pros::battery::get_current() / 1000.0, pros::battery::get_temperature());
    const auto add = [&](const char* text) {
        if (at > 0 && at < static_cast<int>(sizeof(line))) at += std::snprintf(line + at, sizeof(line) - at, "%s", text);
    };
    const auto addTemps = [&](const pros::MotorGroup& motors) {
        for (const double c : motors.get_temperature_all()) {
            char one[12];
            std::snprintf(one, sizeof(one), " %.0f", c);
            add(one);
        }
    };
    addTemps(leftMotors);
    add(" C, drive right");
    addTemps(rightMotors);
    add(" C, lift");
    addTemps(cascade);
    add(" C, intake");
    addTemps(xMotors);
    add(" C (a motor cuts its power from 55 C)");
    runlog::print("%s\n", line);
}

// HOT MOTOR warning (2026-12-02): before a test run, any drive, lift or intake motor at HOT_MOTOR_C or more makes the
// controller rumble and show which, and puts a warning in the log. It does not stop the run. Why: a skills run that
// day started with the lift at 60 C, and five of its nine scores started 110 to 600 short of their height; the run
// said nothing about the code, and that was only found reading the log afterwards
constexpr double HOT_MOTOR_C = 55;

// the hottest motor at HOT_MOTOR_C or more: its group's name (short, for the controller's screen), its temperature in
// `celsius`; nullptr when none is. A motor that is not connected reads infinity and is skipped
const char* hottestMotor(double& celsius) {
    struct Group {
            const char* name;
            const pros::MotorGroup* group;
    };
    const Group groups[] = {{"LIFT", &cascade}, {"DRIVE L", &leftMotors}, {"DRIVE R", &rightMotors},
                            {"INTAKE", &xMotors}};
    const char* hot = nullptr;
    celsius = 0;
    for (const Group& g : groups)
        for (const double c : g.group->get_temperature_all())
            if (std::isfinite(c) && c >= HOT_MOTOR_C && c > celsius) {
                hot = g.name;
                celsius = c;
            }
    return hot;
}

// TURN MEASURE (hold A + LEFT, below): the mean of one side's motors
double groupMean(const std::vector<double>& values) {
    double sum = 0;
    for (const double v : values) sum += v;
    return values.empty() ? 0 : sum / values.size();
}

// one side's speed (motor rpm)
double groupRpm(const pros::MotorGroup& group) { return groupMean(group.get_actual_velocity_all()); }

// the straight line volts = kS + kV x rpm through one side's measured points (least squares; a level where the side
// barely moved is left out). {0, 0}, which the library refuses, when there are too few points
lemlib::SideLaw fitSideLaw(const float rpm[], const int mv[], int count) {
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    int n = 0;
    for (int k = 0; k < count; k++) {
        if (rpm[k] < 15) continue;
        const double x = rpm[k], y = mv[k] / 1000.0;
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        ++n;
    }
    const double den = n * sxx - sx * sx;
    if (n < 3 || den <= 0) return {0, 0};
    double kV = (n * sxy - sx * sy) / den;
    double kS = (sy - kV * sx) / n;
    if (kS < 0) { // a line that would start below zero volts: through zero in its place
        kS = 0;
        kV = sxy / sxx;
    }
    return {static_cast<float>(kS), static_cast<float>(kV)};
}

} // namespace

// (2026-12-04) at program start, before any auton or driver control: B's reset once (the lift down to its bottom
// stop and zeroed there, then up to B's height; the roller homed), so the lift's zero is right from the start. Not
// while disabled (under field control the motors can't move, and the homing would zero wherever the lift sits)
// (2026-12-04, later) run STARTUP_RESET_DELAY_MS after initialize() asks for it, from a task of its own: asked for
// straight away in initialize(), the lift never moved (read 0 and "on the bottom" after 290 ms, zeroed in the air)
constexpr int STARTUP_RESET_DELAY_MS = 1000;
void startupReset() {
    static bool started = false;
    if (started) return;
    started = true;
    new pros::Task([] {
        pros::delay(STARTUP_RESET_DELAY_MS);
        if (pros::competition::is_disabled()) {
            std::printf("[startup] B's reset skipped: disabled\n");
            // (2026-12-06) say so on the controller: the lift's zero is then its power-on spot (126 to 272 above the
            // bottom on today's boots) until the first B, and skills()' first lift is a guess (startLiftReady,
            // src/auton/skills.cpp). Starting the program before the field cable goes in avoids it
            master.set_text(2, 0, "LIFT NOT ZEROED   ");
            return;
        }
        std::printf("[startup] B's reset: lift at %.0f\n", cascade.get_position());
        macros::setResetLiftDeg(subsystems::CASCADE_LOAD + B_LIFT_EXTRA_DEG);
        macros::request(macros::Macro::ResetAll, true);
    }, "startupReset");
}

void driverControl() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    bool braking = false;
    const std::uint32_t start = pros::millis();

    // seed twice so now == before: a button already held when driver control
    // starts must not count as a fresh press
    for (Button* b : ALL) b->update();
    for (Button* b : ALL) b->update();

    while (true) {
        for (Button* b : ALL) b->update();

        // true while nothing else claims the D-pad. Nothing does at the moment (the PID tab is
        // edited on the touchscreen), but the D-pad handlers keep the parameter so one can again
        // Hold A: LEFT / RIGHT step through the routines on the controller (src/ctrlselect.cpp), and the D-pad
        // does nothing else meanwhile
        // Shelved (ctrlselect::ENABLED in autons.hpp is false): the D-pad is then always free, as before
        if (ctrlselect::ENABLED && A.now && (LEFT.pressed() || RIGHT.pressed())) {
            ctrlselect::step(RIGHT.pressed() ? 1 : -1);
            aUsed = true; // holding A on must not swap the heights
        }
        if (ctrlselect::ENABLED) ctrlselect::pump();
        const bool dpadFree = !(ctrlselect::ENABLED && A.now);

        // BIAS TEST: hold A, press UP (forwards) or DOWN (backwards), 2026-12-02. Both sides get the same power
        // (with the side bias the library's drives use, lemlib::DRIVE_BIAS_FORWARD / _BACKWARD in pid.hpp) and no
        // steering at all, for BIAS_TEST_IN, and the [BIAS] line says how far the heading moved meanwhile and what
        // bias to try: a robot whose sides match drives dead straight. Needs about 4 ft clear ahead (or behind).
        // A stick stops it. Never under field control. Blocks this loop until it ends
        if (A.now && (UP.pressed() || DOWN.pressed()) && !pros::competition::is_connected()) {
            constexpr int BIAS_TEST_POWER = 80;    // out of 127
            constexpr float BIAS_TEST_IN = 36;
            constexpr int BIAS_TEST_MAX_MS = 2500;
            constexpr int BIAS_TEST_SKIP_MS = 300; // getting up to speed: the heading is taken from after this
            constexpr float BIAS_TRACK_IN = 11.61; // track width (robot-config.cpp)
            const bool forwards = UP.pressed();
            const int way = forwards ? 1 : -1;
            const float bias = forwards ? lemlib::DRIVE_BIAS_FORWARD : lemlib::DRIVE_BIAS_BACKWARD;
            macros::cancel();
            pathStop("a bias test started");
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
            const lemlib::Pose start = chassis.getPose();
            lemlib::Pose from = start; // where the measuring starts, once up to speed
            bool measuring = false;
            const std::uint32_t t0 = pros::millis();
            while (pros::millis() - t0 < BIAS_TEST_MAX_MS && chassis.getPose().distance(start) < BIAS_TEST_IN) {
                if (std::abs(master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) > 20 ||
                    std::abs(master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)) > 20)
                    break;
                if (!measuring && pros::millis() - t0 >= BIAS_TEST_SKIP_MS) {
                    from = chassis.getPose();
                    measuring = true;
                }
                leftMotors.move(static_cast<int>(way * BIAS_TEST_POWER * (1 + bias)));
                rightMotors.move(static_cast<int>(way * BIAS_TEST_POWER * (1 - bias)));
                pros::delay(10);
            }
            const lemlib::Pose cut = chassis.getPose(); // as the power is cut: the braking adds a twist of its own
            leftMotors.brake();
            rightMotors.brake();
            const float dist = from.distance(cut);
            const float turned = cut.theta - from.theta; // deg, + = clockwise
            // the left side minus the right side, as a share of their speed: track x turn (rad) / distance. Going
            // backwards a faster left side turns the robot the other way, hence `way`. Half of it goes on each side
            const float diff = dist > 1 ? way * BIAS_TRACK_IN * turned * 0.0174533f / dist : 0;
            if (measuring && dist > 12)
                std::printf("[BIAS] %s power=%d bias=%+.3f: %.1f in, heading %+.2f deg (%s): the left side ran %.1f%% "
                            "%s than the right. Try DRIVE_BIAS_%s = %+.3f\n", forwards ? "FORWARDS" : "BACKWARDS",
                            BIAS_TEST_POWER, bias, dist, turned, turned > 0 ? "clockwise" : "counter-clockwise",
                            std::fabs(diff) * 100, diff > 0 ? "faster" : "slower", forwards ? "FORWARD" : "BACKWARD",
                            bias - diff / 2);
            else
                std::printf("[BIAS] %s: stopped after %.1f in, too short to tell\n",
                            forwards ? "FORWARDS" : "BACKWARDS", start.distance(cut));
            printHealth("after the bias test");
            char biasLine[20];
            std::snprintf(biasLine, sizeof(biasLine), "BIAS %+.2f deg     ", turned);
            master.set_text(0, 0, biasLine);
            pros::delay(300);
            chassis.setBrakeMode(braking ? pros::E_MOTOR_BRAKE_BRAKE : pros::E_MOTOR_BRAKE_COAST);
            for (Button* b : ALL) b->update(); // presses during the drive are stale
            for (Button* b : ALL) b->update();
            aUsed = true; // holding A on after it must not swap the heights
            continue;
        }

        // TURN SPEED CORRECTION on / off: hold A, press RIGHT (2026-12-02; pid.hpp). Off at start-up; each press
        // switches it, until the program restarts. The spin test's line (hold A + X) says which it was, and a test
        // run (hold A + B) after it runs with it. Never under field control
        if (A.now && RIGHT.pressed() && !ctrlselect::ENABLED && !pros::competition::is_connected()) {
            const bool on = lemlib::getTurnSpeedKp() == 0;
            lemlib::setTurnSpeedKp(on ? lemlib::TURN_SPEED_KP_ON : 0);
            std::printf("[SPEED] turn speed correction %s (%.3f V per rpm); turn balance %s\n", on ? "ON" : "off",
                        lemlib::getTurnSpeedKp(), lemlib::getTurnBalance().on ? "on" : "off");
            master.set_text(0, 0, on ? "SPEED FIX on     " : "SPEED FIX off    ");
            aUsed = true; // holding A on after it must not swap the heights
        }

        // TURN MEASURE: hold A, press LEFT (2026-12-02). Measures each side of the drive for the turn balance
        // (pid.hpp): the robot spins in place, clockwise and then back counter-clockwise, at four fixed voltages
        // each way (the same on both sides, no PID), and each side's motor speed is averaged over the end of every
        // level. A straight line through each side's four points gives its kS and kV; the [MEASURE] lines print the
        // points and the numbers, and the balance is switched on with them until the program restarts (the spin
        // test, hold A + X, then shows what it does). About 7 s, a little over one whole turn each way: lift down,
        // 3 ft clear all round. A stick stops it and changes nothing. Never under field control. Blocks this loop
        if (A.now && LEFT.pressed() && !ctrlselect::ENABLED && !pros::competition::is_connected()) {
            constexpr int LEVELS = 4;
            constexpr int LEVEL_MV[LEVELS] = {3500, 5000, 6500, 8000};
            constexpr int LEVEL_MS = 700;
            constexpr int LEVEL_AVG_MS = 300; // the speed is averaged over this much at the end of each level
            constexpr int MEASURE_REST_MS = 500;
            macros::cancel();
            pathStop("a turn measurement started");
            printHealth("before the turn measurement");
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
            float rpm[2][2][LEVELS] = {}; // [0 clockwise, 1 counter-clockwise][0 left, 1 right][level]
            bool stickStop = false;
            for (int dir = 0; dir < 2 && !stickStop; dir++) {
                const int way = dir == 0 ? 1 : -1; // clockwise: the left side forwards, the right side backwards
                for (int k = 0; k < LEVELS && !stickStop; k++) {
                    double sum[2] = {0, 0};
                    double watts[2] = {0, 0}; // each side's electrical power per motor, over the same stretch
                    int n = 0;
                    const std::uint32_t t0 = pros::millis();
                    while (pros::millis() - t0 < LEVEL_MS) {
                        if (std::abs(master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) > 20 ||
                            std::abs(master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)) > 20) {
                            stickStop = true;
                            break;
                        }
                        leftMotors.move_voltage(way * LEVEL_MV[k]);
                        rightMotors.move_voltage(-way * LEVEL_MV[k]);
                        if (pros::millis() - t0 >= LEVEL_MS - LEVEL_AVG_MS) {
                            sum[0] += std::fabs(groupRpm(leftMotors));
                            sum[1] += std::fabs(groupRpm(rightMotors));
                            watts[0] += groupMean(leftMotors.get_power_all());
                            watts[1] += groupMean(rightMotors.get_power_all());
                            ++n;
                        }
                        pros::delay(10);
                    }
                    if (stickStop || n == 0) break;
                    rpm[dir][0][k] = static_cast<float>(sum[0] / n);
                    rpm[dir][1][k] = static_cast<float>(sum[1] / n);
                    std::printf("[MEASURE] turn %s %.1f V: left %.0f rpm %.1f W (%s), right %.0f rpm %.1f W (%s), "
                                "battery %.2f V\n", dir == 0 ? "CW" : "CCW", LEVEL_MV[k] / 1000.0, rpm[dir][0][k],
                                watts[0] / n, dir == 0 ? "forwards" : "backwards", rpm[dir][1][k], watts[1] / n,
                                dir == 0 ? "backwards" : "forwards", pros::battery::get_voltage() / 1000.0);
                }
                leftMotors.brake();
                rightMotors.brake();
                pros::delay(MEASURE_REST_MS);
            }
            if (stickStop) {
                std::printf("[MEASURE] stopped by a stick: nothing changed\n");
                master.set_text(0, 0, "MEASURE stopped   ");
            } else {
                const lemlib::SideLaw leftFwd = fitSideLaw(rpm[0][0], LEVEL_MV, LEVELS);
                const lemlib::SideLaw rightRev = fitSideLaw(rpm[0][1], LEVEL_MV, LEVELS);
                const lemlib::SideLaw leftRev = fitSideLaw(rpm[1][0], LEVEL_MV, LEVELS);
                const lemlib::SideLaw rightFwd = fitSideLaw(rpm[1][1], LEVEL_MV, LEVELS);
                lemlib::setTurnBalance({leftFwd, leftRev, rightFwd, rightRev, true});
                const bool on = lemlib::getTurnBalance().on;
                std::printf("[MEASURE] TURN_BALANCE_DEFAULT = {{%.3f, %.5f}, {%.3f, %.5f}, {%.3f, %.5f}, {%.3f, %.5f}, "
                            "true}; // left fwd, left rev, right fwd, right rev: kS volts, kV volts per rpm. %s\n",
                            leftFwd.kS, leftFwd.kV, leftRev.kS, leftRev.kV, rightFwd.kS, rightFwd.kV, rightRev.kS,
                            rightRev.kV, on ? "Balance ON until the program restarts" : "REFUSED: balance stays off");
                // what it does to a turn at 6 V (power 63.5)
                std::printf("[MEASURE] a 6.0 V turn now sends: clockwise left %.2f V, right %.2f V; counter-clockwise "
                            "left %.2f V, right %.2f V\n", lemlib::turnBalanced(true, 63.5f) * 12 / 127,
                            -lemlib::turnBalanced(false, -63.5f) * 12 / 127,
                            -lemlib::turnBalanced(true, -63.5f) * 12 / 127,
                            lemlib::turnBalanced(false, 63.5f) * 12 / 127);
                master.set_text(0, 0, on ? "BALANCE on       " : "BALANCE refused  ");
            }
            printHealth("after the turn measurement");
            pros::delay(300);
            chassis.setBrakeMode(braking ? pros::E_MOTOR_BRAKE_BRAKE : pros::E_MOTOR_BRAKE_COAST);
            for (Button* b : ALL) b->update(); // presses during it are stale
            for (Button* b : ALL) b->update();
            aUsed = true; // holding A on after it must not swap the heights
            continue;
        }

        // SPIN TEST: hold A, press X (2026-12-02; the teaching run that stopped after turn 2 was on this button,
        // and is off it for now: hold A + Y still stops after turn 3). The robot turns 180 on the spot with LemLib's
        // own turn, clockwise on the first press, back counter-clockwise on the next, and so on, and prints the pose
        // before and after as a [SPIN] line. A robot that spins exactly on its tracking centre leaves x and y where
        // they were; what the line shows is what the odometry adds per turn plus what the robot really moved (mark
        // the floor under a corner to tell the two apart). The raw wheel readings are in it too: over 180 deg the
        // sideways wheel, 3.78 in from the spin point, should roll about 685 deg and the forward one, 0.42 in from
        // it, about 76. Never under field control. Blocks this loop until the turn ends (2.5 s at most)
        if (A.now && X.pressed() && !pros::competition::is_connected()) {
            static int spinCount = 0;
            constexpr int SPIN_TIMEOUT_MS = 2500;
            constexpr int SPIN_REST_MS = 400; // standing still before the "after" reading
            macros::cancel();
            pathStop("a spin test started");
            const bool clockwise = spinCount % 2 == 0;
            ++spinCount;
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
            const lemlib::Pose before = chassis.getPose();
            const double vert0 = verticalEncoder.get_position() / 100.0;   // centidegrees -> degrees
            const double horiz0 = horizontalEncoder.get_position() / 100.0;
            const std::uint32_t t0 = pros::millis();
            // the base class's turn: the team's own adds a minimum speed to small turns, and this must settle
            // (the way round is given: at exactly 180 either way is "the short way")
            chassis.lemlib::Chassis::turnToHeading(
                before.theta + (clockwise ? 180.0f : -180.0f), SPIN_TIMEOUT_MS,
                {.direction = clockwise ? lemlib::AngularDirection::CW_CLOCKWISE
                                        : lemlib::AngularDirection::CCW_COUNTERCLOCKWISE});
            chassis.waitUntilDone();
            const std::uint32_t ms = pros::millis() - t0;
            pros::delay(SPIN_REST_MS);
            const lemlib::Pose after = chassis.getPose();
            std::printf("[SPIN] n=%d dir=%s before x=%.3f y=%.3f theta=%.2f after x=%.3f y=%.3f theta=%.2f "
                        "moved dx=%+.3f dy=%+.3f (%.2f in) turned=%+.2f ms=%lu vert_deg=%+.1f horiz_deg=%+.1f "
                        "balance=%s speedfix=%s\n",
                        spinCount, clockwise ? "CW" : "CCW", before.x, before.y, before.theta, after.x, after.y,
                        after.theta, after.x - before.x, after.y - before.y, before.distance(after),
                        after.theta - before.theta, static_cast<unsigned long>(ms),
                        verticalEncoder.get_position() / 100.0 - vert0,
                        horizontalEncoder.get_position() / 100.0 - horiz0,
                        lemlib::getTurnBalance().on ? "on" : "off", lemlib::getTurnSpeedKp() != 0 ? "on" : "off");
            printHealth("after the spin");
            char spinLine[20];
            std::snprintf(spinLine, sizeof(spinLine), "SPIN %s %.2f in   ", clockwise ? "CW" : "CCW",
                          before.distance(after));
            master.set_text(0, 0, spinLine);
            chassis.setBrakeMode(braking ? pros::E_MOTOR_BRAKE_BRAKE : pros::E_MOTOR_BRAKE_COAST);
            for (Button* b : ALL) b->update(); // presses during the turn are stale
            for (Button* b : ALL) b->update();
            aUsed = true; // holding A on after it must not swap the heights
            continue;
        }

        // TEST RUN: hold A, press B -> run the auton picked on the brain.
        // Never with field control or a competition switch attached: there,
        // autonomous() is how autons run. Blocks this loop until the routine ends
        // Hold A, press X is the TEACHING RUN: the same test run as hold A, press B, but it also stops by itself
        // after one chosen turn (TEACH_STOP_AFTER_TURN, src/auton/common.hpp). In either, Y stops the routine at once
        // wherever it is; after that the
        // path is recorded without zeroing the pose, so pushing the robot on by hand and tapping Y gives the rest
        // of the way in the routine's own coordinates
        // hold A + Y: stop after turn 3 (the scoop). (hold A + X stopped after turn 2, facing along the wall, until
        // 2026-12-02: that button is the spin test above now)
        // (2026-12-06) hold A + Y is the TEACHING MARK now, not the teaching run: a [MARK] line with the pose as it
        // is, nothing zeroed and nothing moved. After a test run the pose is still in the routine's coordinates, so
        // pushing the robot by hand to where it should have been and marking it gives that spot as the routine
        // would write it. (Y alone has been the lift to the preload height since 2026-12-04, Y_CAL_MARKS above.)
        // For an hour the same evening this button was the SD dump: that is the Tests tab's SD DUMP, hold A + B.
        // The teaching run's code stays below, with no button. Never under field control
        if (A.now && Y.pressed() && !pros::competition::is_connected()) {
            calPrintMark();
            master.rumble(".");
        }
        const int teachStop = 0; // was: !A.now ? 0 : Y.pressed() ? 3 : 0 (hold A + Y, stop after turn 3)
        const bool teachRun = teachStop > 0;
        if (A.now && (B.pressed() || teachRun) && !pros::competition::is_connected()) {
            const int routine = lemlib::selector::auton;
            char line[20];
            if (routine == 999) {
                // nothing picked on the brain: say so instead of silently doing nothing
                master.set_text(0, 0, "NO ROUTINE PICKED ");
                master.rumble("-");
            } else if (routine == -5) {
                // "SD DUMP" on the Tests tab: the newest run log on the SD card goes out over the serial link
                // (src/runlog.cpp, tools/sdlog.py). Nothing moves, and it must not start a run log of its own
                runlog::dumpLatest();
                master.set_text(0, 0, "SD DUMP           ");
            } else if (imuwatch::drifting() && routine != -3) { // -3 is the inertial sensor test itself
                // the heading is sliding by itself: the routine would spin or drive off (src/imuwatch.cpp)
                runlog::print("[test] routine %d not run: the heading creeps %.2f deg/s standing still. Restart the "
                            "program with the robot completely still\n", routine, imuwatch::driftDps());
                master.set_text(0, 0, "IMU DRIFT: RESTART");
                master.rumble("---");
            } else {
                macros::cancel();
                // as autonomous() does (main.cpp): a B reset cut short by this run (the start-up one, if the run is
                // started straight after the program comes up) must not leave its higher lift for the routine's own
                // resets (2026-12-06: farSide's homing went up to 290 instead of 90 in two test runs)
                macros::setResetLiftDeg(-1);
                pathStop("a test run started");
                runlog::startRun(routine); // a new file on the SD card, if a card is in; ended by runlog::stop() below
                runlog::print("[test] running routine %d\n", routine);
                std::snprintf(line, sizeof(line), "RUN #%-13d", routine);
                master.set_text(0, 0, line);

                // the battery and the motors' temperatures before and after the run (2026-12-02; printHealth, above)
                printHealth("before the run");
                double hotC = 0;
                if (const char* hot = hottestMotor(hotC)) {
                    runlog::print("[HEALTH] WARNING: %s motor at %.0f C before the run (power is cut from %.0f C): this "
                                "run will be weak, do not judge the code by it\n", hot, hotC, HOT_MOTOR_C);
                    std::snprintf(line, sizeof(line), "HOT %s %.0fC      ", hot, hotC);
                    pros::delay(60); // the controller takes one message per 50 ms, and RUN # was just sent
                    master.set_text(0, 0, line);
                    pros::delay(60);
                    master.rumble("- - -");
                }

                const std::uint32_t t0 = pros::millis();
                setTestRun(true); // Y stops it from here on (src/auton/common.cpp)
                setTeachRun(teachStop); // a teaching run also stops by itself after that turn
                runAuton(routine);
                setTestRun(false);
                setTeachRun(0);
                printHealth("after the run");
                yHoldDone = true; // a Y that started or stopped the run must not zero the pose or print a mark
                if (testRunWasStopped()) {
                    pathStartHere();
                    // the Y that stopped the run is still down: it must neither zero the pose (a "hold")
                    // nor print a mark when it is let go
                    yHoldDone = true;
                }
                const std::uint32_t ms = pros::millis() - t0;
                // skills routines (101..200) get the 60s skills period, the rest a match's 15s
                const bool skills = routine >= 101 && routine <= 200;
                // a test run (negative number) has no time limit
                const std::uint32_t limitMs = routine < 0 ? UINT32_MAX : skills ? 60000 : 15000;

                // stop the cascade and roller, but leave the intake as the routine left it
                // (an auton that ends intaking keeps intaking; LEFT/RIGHT stop it)
                cascade.brake();
                rollerTurn.brake();
                runlog::print("[test] routine %d done in %.1fs%s\n", routine, ms / 1000.0,
                            ms <= limitMs ? "" : skills ? "  (OVER the 60s skills period)" : "  (OVER the 15s autonomous period)");
                pros::delay(60); // the controller drops updates under 50ms apart
                std::snprintf(line, sizeof(line), "#%d %.1fs%-10s", routine, ms / 1000.0, ms <= limitMs ? "" : skills ? " >60s!" : " >15s!");
                master.set_text(0, 0, line);
                runlog::stop(); // the test run's file on the SD card ends here (include/runlog.hpp)
            }
            chassis.setBrakeMode(braking ? pros::E_MOTOR_BRAKE_BRAKE : pros::E_MOTOR_BRAKE_COAST);
            for (Button* b : ALL) b->update(); // presses during the run are stale
            for (Button* b : ALL) b->update();
            aUsed = true; // holding A on after a test run must not swap the heights
            continue;
        }

        drive();
        intakeControls(dpadFree);
        clawControls();
        cascadeControls(dpadFree);
        macroControls(dpadFree);
        rollerAControls();
        calControls();
        applyPendingRoller(); // after Y, so an unblocked move goes out the same tick
        rollerMainTimeout(); // ends the X / UP deploy spin after ROLLER_SPIN_MS

        if (!braking && pros::millis() - start >= BRAKE_AFTER_MS) {
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
            braking = true;
        }

        pros::delay(10);
    }
}
