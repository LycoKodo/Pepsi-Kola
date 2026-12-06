// SKILLS: the skills run and the close side match routine are this one routine (Qual tab "closeside", routine 2).
// In a match the field ends it at 15 s; in skills it runs all 60 s. PIN5 TEST (Tests tab, routine -4) runs its second
// half. Its numbers are in skillsNumbers.hpp. What it shares with farside (the Y stop button, waits, the scoring
// motion, L1's grab, back-ups, liftDrive) is in common.hpp.
//
// THE ROUTE. skills() is at the bottom of this file and calls one function per step, in this order:
//   startOfRun      toggleB one turn, then swing off the wall about the left wheels           START_*
//   scorePreload    drive to goal 1 lifting, score, push while it scores, back off + B          GOAL_*, PRELOAD_*
//   pin1            grab pin 1, turn, score on goal 1 from the side (level 1), back off + B     PIN_*, GOAL2_*
//   pin2            grab pin 2, turn, score on goal 1 from the front (level 2)                  PIN2_*, GOAL3_*
//   pins3And4       twice: back off + B, turn to the loader (90), straight in and grab, back,   thirdPinCycle()
//                   score on goal 1 from the front (levels 3 and 4)                             PIN34_*, PIN4_*
//   grabPin5        back toward the loader, turn to 90, creep in, grab                          PIN5_*
//   scorePin5       back out, turn to goal 2's side face, straight in, score                   backOntoGoal5Line()
//   pins6To8        three times: off goal 2, turn to 90, straight in to the loader, grab,       wallPinCycle()
//                   back to goal 2, score on the stack (levels 1, 2, 3)                         GOAL5_*, PIN68_*
//   pin9            grab pin 9 and keep it; sidestep, straight back 45 in, turn to 0            PIN9_*
//   theEnd          wiggle, back, turn to 180, straight in to the last goal, score pin 9        END_*
// Goal 1 is next to the start, goal 2 by the match loader. The helpers above skills() are the steps' parts.
#include <algorithm>
#include <cmath>
#include <functional>
#include "main.h"
#include "autons.hpp"
#include "macros.hpp"
#include "robot-config.hpp"
#include "runlog.hpp"
#include "subsystems.hpp"
#include "common.hpp"
#include "skillsNumbers.hpp"

using namespace auton;

namespace {

// L1's grab driving straight ahead without the odometry (defined below, with pins 6-8; pins 3 and 4 use it too)
std::uint32_t straightInGrab(const char* what, float heading, float maxIn, bool easeIn = false, bool asPin5 = false,
                            int maxMs = 0, float lineY = NAN, float slowToX = NAN);

// (2026-12-02) false around pins 6 and 7: on goal 2's side face the first stall is already against the goal (the push
// on moved 0.0-0.4 in after it and cost 0.2-0.5 s), so they score on it. Pins 5 and 8 still push on
bool goal5PushOn = true;
// the heading the current cycle turned to at the turn spot (set by backOntoGoal5Line): the drive in, and the back-up
// off the goal after the score, use it
float goal5SideThetaNow = GOAL5_SIDE_THETA;
// where the last grab ended and where the robot turned toward the goal (set by backOntoGoal5Line); the way back to the
// loader (wallPinCycle) returns to both
lemlib::Pose goal5SideGrabEnd(0, 0, 0), goal5SideTurnSpot(0, 0, 0);
// the line the grabs are driven along: y where pin 5's grab ended, the first of the run (NAN until then). The drive back
// to the loader steers onto it (2026-12-02: following each last grab's own line, the grabs walked 1.5 in to the right
// over the cycles and pins 7 and 8 were missed)
float goal5SideLineY = NAN;
float goal5SideLineX = NAN;

bool back3TargetSet = false;

// the pin's position as pin 3's catch saw it (NAN until then). Both x and y: the pin sits in the middle of the claw
// when it's caught, so it is straight ahead of the robot, and pins 3-8 all come off the same spot (2026-11-29: x
// only at first)
float pinAnchorX = NAN, pinAnchorY = NAN;
// and the heading pin 3 was caught at (PIN_ANCHOR_MAX_TWIST_DEG)
float pinAnchorTheta = NAN;
void anchorOnPin(const char* which) {
    if (!PIN_ANCHOR_ON) return;
    if (!lastCatch.valid) {
        runlog::print("[anchor] %s: no catch (claw closed on its timeout), not corrected\n", which);
        return;
    }
    const float off = std::remainder(lastCatch.pose.theta - PIN3_THETA, 360.0f);
    if (std::fabs(off) > PIN_ANCHOR_MAX_HEADING_OFF_DEG) {
        runlog::print("[anchor] %s: caught %.1f deg off 90, not corrected\n", which, off);
        return;
    }
    // the pin: the sensor's reading straight ahead of the robot
    const float h = lemlib::degToRad(lastCatch.pose.theta);
    const float ahead = lastCatch.mm / 25.4f;
    const float seenX = lastCatch.pose.x + ahead * std::sin(h);
    const float seenY = lastCatch.pose.y + ahead * std::cos(h);
    if (!std::isnan(pinAnchorTheta) &&
        std::fabs(std::remainder(lastCatch.pose.theta - pinAnchorTheta, 360.0f)) > PIN_ANCHOR_MAX_TWIST_DEG) {
        runlog::print("[anchor] %s: caught %.1f deg twisted from pin 3's heading, not corrected\n", which,
                    std::remainder(lastCatch.pose.theta - pinAnchorTheta, 360.0f));
        return;
    }
    if (std::isnan(pinAnchorX)) {
        pinAnchorX = seenX;
        pinAnchorY = seenY;
        pinAnchorTheta = lastCatch.pose.theta;
        runlog::print("[anchor] %s: reference set, pin at (%.1f, %.1f), heading %.1f\n", which, seenX, seenY,
                    pinAnchorTheta);
        return;
    }
    // x only (2026-11-30): the sensor looks straight ahead along 90, so it measures x. The y it gives is just the y the
    // robot was driving along (the claw catches a pin a couple of inches off centre too): pin 4 was always caught
    // 1.5-3 in lower than pin 3, and correcting y by that put pin 4's score 2-5 in out front to back
    const float dx = pinAnchorX - seenX;
    constexpr float dy = 0;
    if (std::hypot(dx, dy) > PIN_ANCHOR_MAX_SHIFT_IN) {
        runlog::print("[anchor] %s: correction (%+.1f, %+.1f) in too big, ignored\n", which, dx, dy);
        return;
    }
    // (the heading was put back onto pin 3's too, 2026-11-29, and taken out: pin 4 was caught really 10 deg twisted,
    // the "fix" of +9.9 deg made the heading wrong and its score stalled 10 in short)
    const lemlib::Pose now = chassis.getPose();
    chassis.setPose(now.x + dx, now.y + dy, now.theta);
    runlog::print("[anchor] %s: pin seen at (%.1f, %.1f), reference (%.1f, %.1f): moved (%+.1f, %+.1f) in, now (%.1f, "
                "%.1f)\n", which, seenX, seenY, pinAnchorX, pinAnchorY, dx, dy, now.x + dx, now.y + dy);
}

// L2's grab: the claw stays CLOSED and motors 14/16 intake all the way while driving straight to (x, y) (a
// moveToPoint, full speed then PIN_SLOW_SPEED for the last PIN_SLOW_WITHIN_IN, ending within `exitWithin`). The
// first time the claw sensor sees the pin (within L2_GOT_PIN_MM) ends the drive there, as the other grabs do, and is
// recorded for anchorOnPin.
// @return millis() at the end of the drive, for stopping the intake CLAW_INTAKE_AFTER_MS later (as grabPin's)
// theta: a pose drive ending at that heading (pins 6-8, as their L1 grab drove); NAN = a straight moveToPoint
// stopOnStall: also end the drive the moment the robot stalls (PIN5_STALL_*: both sides under PIN5_STALL_RPM for
// PIN5_STALL_MS, from PIN5_STALL_IGNORE_MS after each drive starts). Without it, blocked by the wall or the stack
// short of the point, it pushed on until both time limits ran out, about 3.5 s (pin 5, 2026-11-30)
// gotMm: the sensor reading that counts as having the pin (L2_GOT_PIN_MM); 0 = no such stop
// openRiseMm > 0: stop when the reading jumps that far above where it started (the claw forced open, PIN5_OPEN_*),
// and print the sensor every 20 ms of the drive afterwards ([L2 trace])
std::uint32_t grabPinL2(float x, float y, float exitWithin = POSE_EXIT_WITHIN_IN, int timeoutMs = TO_PIN_TIMEOUT_MS,
                        float theta = NAN, bool stopOnStall = false, std::int32_t gotMm = L2_GOT_PIN_MM,
                        std::int32_t openRiseMm = 0) {
    while (macros::isRunning(macros::Macro::PlaceRelease)) pros::delay(10); // its outtake would stop the intake
    subsystems::setClaw(false);
    xMotors.move_velocity(subsystems::rpm(100));
    lastCatch.valid = false;
    std::uint32_t driveStart = pros::millis();
    int stillMs = 0;
    bool stalled = false;
    // the claw-forced-open check and its trace
    const std::uint32_t grabStart = pros::millis();
    std::int32_t baseMm = 9999; // the lowest reading in the first PIN5_OPEN_IGNORE_MS
    int highReads = 0;
    bool opened = false;
    constexpr int TRACE_MAX = 200;
    static std::int16_t traceMm[TRACE_MAX];
    int traceN = 0, tick = 0;
    auto watch = [&] {
        if (lastCatch.valid || stalled || opened) return;
        if (openRiseMm > 0) {
            const std::int32_t mm = clawSensor.get_distance();
            if (tick++ % 2 == 0 && traceN < TRACE_MAX) traceMm[traceN++] = static_cast<std::int16_t>(mm);
            if (pros::millis() - grabStart < PIN5_OPEN_IGNORE_MS) {
                if (mm > 0 && mm < baseMm) baseMm = mm;
            } else {
                highReads = mm > baseMm + openRiseMm ? highReads + 1 : 0;
                if (highReads >= PIN5_OPEN_READS) {
                    opened = true;
                    chassis.cancelMotion(); // the claw was forced open: end the drive here (HOLD stops it)
                    return;
                }
            }
        }
        if (stopOnStall) {
            // the scoring drives' stall check, same numbers (2026-11-30): both sides under SCORE_STALL_RPM for
            // SCORE_STALL_MS, from SCORE_STALL_IGNORE_MS into the drive. (A check on pushing above PIN5_STALL_MIN_MV
            // while moving under PIN5_STALL_MOVE_IN in PIN5_STALL_WINDOW_MS was tried the same day and taken out)
            const bool slow = std::fabs(leftMotors.get_actual_velocity()) < SCORE_STALL_RPM &&
                              std::fabs(rightMotors.get_actual_velocity()) < SCORE_STALL_RPM;
            stillMs = slow && pros::millis() - driveStart >= SCORE_STALL_IGNORE_MS ? stillMs + 10 : 0;
            if (stillMs >= SCORE_STALL_MS) {
                stalled = true;
                chassis.cancelMotion(); // blocked: end the drive here (HOLD stops it)
                return;
            }
        }
        const std::int32_t mm = clawSensor.get_distance();
        if (gotMm > 0 && mm > 0 && mm <= gotMm) {
            lastCatch = {true, chassis.getPose(), static_cast<int>(mm)};
            chassis.cancelMotion(); // got it: end the drive here (HOLD stops it)
        }
    };
    const lemlib::Pose pin(x, y);
    auto drive = [&](int ms, float maxSpeed) {
        driveStart = pros::millis();
        stillMs = 0;
        if (std::isnan(theta)) chassis.moveToPoint(x, y, ms, {.forwards = true, .maxSpeed = maxSpeed});
        else chassis.moveToPose(x, y, theta, ms, {.forwards = true, .maxSpeed = maxSpeed});
    };
    drive(timeoutMs, 127);
    while (chassis.isInMotion() && chassis.getPose().distance(pin) > PIN_SLOW_WITHIN_IN) {
        watch();
        pros::delay(10);
    }
    if (chassis.isInMotion() && !lastCatch.valid && !stalled && !opened) {
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // coast through the ~10 ms between the two moves
        chassis.cancelMotion();
        chassis.waitUntilDone();
        drive(PIN_SLOW_TIMEOUT_MS, PIN_SLOW_SPEED);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    }
    if (!lastCatch.valid && !stalled && !opened) waitPose(x, y, theta, exitWithin, watch);
    chassis.waitUntilDone();
    runlog::print("[auton t=%.1fs] L2 grab at (%.1f, %.1f): %.1f in from the point, sensor %d mm now%s%s\n", runS(), x,
                y, chassis.getPose().distance(pin), static_cast<int>(clawSensor.get_distance()),
                lastCatch.valid ? "" : " (never saw the pin on the way)", stalled ? ", stalled" : "");
    if (openRiseMm > 0) {
        runlog::print("[auton] L2 grab: claw %s (started at %d mm)\n", opened ? "forced open: stopped" : "never forced open",
                    static_cast<int>(baseMm));
        runlog::print("[L2 trace] mm every 20 ms:");
        for (int i = 0; i < traceN; i++) runlog::print(" %d", traceMm[i]);
        runlog::print("\n");
    }
    return pros::millis();
}

void turnToPointFast(float x, float y, int timeoutMs, float maxSpeed = 127) {
    chassis.turnToPoint(x, y, timeoutMs, {.maxSpeed = maxSpeed});
    auto off = [x, y] {
        const lemlib::Pose p = chassis.getPose();
        return std::fabs(lemlib::angleError(lemlib::radToDeg(std::atan2(x - p.x, y - p.y)), p.theta, false));
    };
    while (chassis.isInMotion() && off() > FAST_TURN_EXIT_DEG && !stopAsked()) pros::delay(10);
    chassis.cancelMotion();
    chassis.waitUntilDone();
}

// B's reset up to deg (pins 1 and 2: they grab while it runs)
void resetToAutonLoad(double deg = AUTON_LOAD_DEG) {
    macros::setResetLiftDeg(deg);
    macros::request(macros::Macro::ResetAll, true);
}
// B's reset, its lift staying on the bottom this once (setResetLiftDeg is for the next reset only)
void resetWithLiftDown() {
    if (LIFT_DOWN_WHILE_DRIVING) macros::setResetLiftDeg(subsystems::CASCADE_MIN);
    macros::request(macros::Macro::ResetAll, true);
}
// As a grab's drive in starts: the lift up to the loading height. Waits for B's reset first: it zeroes the lift where
// it stops going down, so a move sent to the lift during it would be zeroed in the wrong place. Normally long over
// by now (it starts part way through the back-up, and a turn comes between)
// deg: the height to go to (pin 5 passes CASCADE_MIN: it stays fully down, PIN5_LIFT_FULLY_DOWN)
void liftToLoad(double deg = AUTON_LOAD_DEG) {
    if (!LIFT_DOWN_WHILE_DRIVING) return;
    while (macros::isRunning(macros::Macro::ResetAll) && !stopAsked()) pros::delay(10);
    if (!stopAsked()) cascade.move_absolute(deg, subsystems::rpm(100));
}

// From just after scoring at the third goal: back away (B's reset once clear of the goal), then turn to face the
// third pin. The scoring motion is completely over first (its outtake too): starting a macro cancels the one
// running. B carries on in the macro task during the next drive
// backIn: how far back (pin 5's is less, PIN5_BACK3_IN)
// liftUp: B's reset takes the lift straight up to AUTON_LOAD_DEG, where it rides through the turn (pins 3 and 4,
// PIN34_B_UP_WHILE_TURNING); otherwise it stays on the bottom (resetWithLiftDown)
void backUpAndTurn(float backIn = BACK3_IN, float resetAfterIn = RESET_AFTER_BACK3_IN, bool liftUp = false,
                   const lemlib::Pose* to = nullptr) {
    while (macros::isBusy()) pros::delay(10);
    // to a point (pin 5, PIN5_BACK_TO_PIN4S_POINT): straight off the goal first, still rolling into the rest
    const float straightFirstIn = to != nullptr ? PIN5_BACK_STRAIGHT_FIRST_IN : 0;
    if (straightFirstIn > 0) driveBack(straightFirstIn, BACK_TIMEOUT_MS);
    driveBack(backIn, BACK3_TIMEOUT_MS, [liftUp] {
        if (liftUp) resetToAutonLoad();
        else resetWithLiftDown();
    }, std::max(0.0f, resetAfterIn - straightFirstIn), BACK_EXIT_WITHIN_IN, BACK_MIN_SPEED, to);
    chassis.turnToHeading(PIN3_TURN_THETA, PIN3_TURN_TIMEOUT_MS);
    chassis.waitUntilDone();
}

void exactTurn(const char* what, float heading) {
    const std::uint32_t start = pros::millis();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    leftMotors.brake();
    rightMotors.brake();
    {
        float last = chassis.getPose().theta;
        while (pros::millis() - start < EXACT_TURN_SETTLE_MAX_MS && !stopAsked()) {
            pros::delay(10);
            const float now = chassis.getPose().theta;
            if (std::fabs(now - last) < EXACT_TURN_STILL_DEG) break;
            last = now;
        }
    }
    const float before = chassis.getPose().theta;
    const std::uint32_t turnStart = pros::millis();
    int withinMs = 0;
    while (pros::millis() - turnStart < EXACT_TURN_TIMEOUT_MS && !stopAsked()) {
        const float err = lemlib::angleError(heading, chassis.getPose().theta, false); // + = turn clockwise
        if (std::fabs(err) <= EXACT_TURN_DEG) {
            leftMotors.brake();
            rightMotors.brake();
            withinMs += 10;
            if (withinMs >= EXACT_TURN_HOLD_MS) break;
            pros::delay(10);
            continue;
        }
        withinMs = 0;
        const float power = std::clamp(std::fabs(err) * EXACT_TURN_KP, EXACT_TURN_MIN_POWER, EXACT_TURN_MAX_POWER);
        const int p = static_cast<int>(err > 0 ? power : -power);
        leftMotors.move(p);
        rightMotors.move(-p);
        pros::delay(10);
    }
    leftMotors.brake();
    rightMotors.brake();
    pros::delay(50); // let it stop, then read where it ended
    runlog::print("[auton t=%.1fs] %s: exact turn to %.1f, heading %.2f -> %.2f after %u ms\n", runS(), what, heading,
                before, chassis.getPose().theta, static_cast<unsigned>(pros::millis() - start));
}

// The point straight ahead of the robot, along `heading`, level with the pin (pinX, pinY): the grab drives there
// (grabPin with theta NAN, a moveToPoint), so after the turn to exactly `heading` it goes dead straight, with no
// sideways correction. A moveToPose to the pin itself ending at 90 curved sideways (to the left) whenever the robot
// wasn't exactly in line with the pin after backing up; turnToPoint at the pin instead didn't turn all the way to 90
// (2026-11-29)
lemlib::Pose straightAheadTo(float pinX, float pinY, float heading) {
    const lemlib::Pose now = chassis.getPose();
    const float h = lemlib::degToRad(heading);
    const float along = (pinX - now.x) * std::sin(h) + (pinY - now.y) * std::cos(h);
    return lemlib::Pose(now.x + along * std::sin(h), now.y + along * std::cos(h));
}

// (x, y) moved `in` further along `heading`: a grab aimed there carries on past the point until the sensor sees the
// pin (PIN_SEARCH_PAST_IN)
lemlib::Pose pastPoint(float x, float y, float heading, float in) {
    const float h = lemlib::degToRad(heading);
    return lemlib::Pose(x + in * std::sin(h), y + in * std::cos(h));
}

void straightInScore(const char* what, float heading, float inIn, int power, int endPower, float easeIn,
                     int rampPerTick, int timeoutMs, double liftDeg, int liftPct, std::uint32_t closedAt,
                     double floorDeg, float lineX = NAN, float lineY = NAN, int settleMs = 0,
                     bool holdStill = false);
void thirdPinCycle(double liftDeg, double floorDeg, float pinX, float pinY, float goalX, float goalY,
                   float maxSpeed = 127, bool allTheWay = false, float earlyIn = SCORE_EARLY_IN,
                   int stallWaitMs = 0, float pushOnIn = 0, float slowWithinIn = 0, float slowSpeed = 127,
                   bool gentleLineUp = false) {
    // B's reset once clear of the goal (RESET_AFTER_BACK_IN). The scoring motion is completely over first (its
    // outtake too): starting a macro cancels the one running. B carries on in the macro task during the drive to
    // the pin
    backUpAndTurn(BACK3_IN, PIN34_RESET_AFTER_IN, PIN34_B_UP_WHILE_TURNING);
    back3Target = lastBackTarget; // (pin 5's back-up aims at the same point: PIN5_BACK_TO_PIN4S_POINT)
    back3TargetSet = true;

    // the pin: the same straight drive in as pins 6-8 (straightInGrab: held on 90 by the inertial sensor, fast, then
    // gentle once the claw sensor sees the pin, L1's grab), 2026-11-30. (Before: a drive to the point straight ahead
    // along 90, straightAheadTo, PIN_SEARCH_PAST_IN past it, half speed for the last 3 in, grabPin. L2's grab, as for
    // pin 5, was tried here and on pins 6-8 2026-11-29 and taken out.) The reset may still be running: it uses the
    // lift and roller, the grab doesn't
    (void)pinX;
    (void)pinY;
    const std::uint32_t closedAt = straightInGrab("pin 3/4", PIN3_THETA, PIN34_GRAB_MAX_IN);
    if (!PIN_ANCHOR_FROM_PIN5) anchorOnPin("pin 3/4");
    // back away from the pin (motors 14/16 keep intaking their 2 s after the grab, as L1; liftDrive stops them)
    driveBack(BACK4_IN, BACK4_TIMEOUT_MS);

    // back to the third goal's point, lifting on the way, and score there (scoring starts SCORE_EARLY_IN out, as
    // at the other goals). B's reset is long over by now; wait for it if not, so it doesn't fight the lift
    while (macros::isRunning(macros::Macro::ResetAll)) pros::delay(10);
    if (gentleLineUp && PIN4_CURVE_IN) {
        cascade.move_absolute(liftDeg, subsystems::rpm(LIFT_PERCENT)); // up on the way
        turnToPointFast(goalX, goalY + PIN34_LINEUP_ABOVE_IN, RETURN_TURN_TIMEOUT_MS, PIN4_LINEUP_TURN_MAX_SPEED);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
        straightInScore("pin 4 (curve)", GOAL3_THETA, 0, PIN4_CURVE_POWER, PIN4_CURVE_POWER, 0,
                        PIN4_CURVE_RAMP_PER_TICK, PIN4_CURVE_TIMEOUT_MS, liftDeg, LIFT_PERCENT, closedAt, floorDeg,
                        goalX, goalY, PIN4_STALL_WAIT_MS, true); // settles 300 ms, then scores held still
        finishScore();
        return;
    }
    if (PIN34_LINE_UP && !stopAsked()) {
        cascade.move_absolute(liftDeg, subsystems::rpm(LIFT_PERCENT)); // up on the way (liftDrive sends it again)
        const float spotY = goalY + PIN34_LINEUP_ABOVE_IN;
        if (PIN34_LINEUP_SMOOTH) {
            turnToPointFast(goalX, spotY, RETURN_TURN_TIMEOUT_MS);
            chassis.moveToPose(goalX, spotY, GOAL3_THETA, PIN34_LINEUP_TIMEOUT_MS,
                               {.forwards = true, .minSpeed = PIN34_LINEUP_MIN_SPEED,
                                .earlyExitRange = PIN34_LINEUP_EXIT_IN});
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // rolls on into the drive in
            chassis.waitUntilDone();
            runlog::print("[auton t=%.1fs] pin 3/4: lined up (no stop) at (%.1f, %.1f) (spot (%.1f, %.1f)), heading %.1f\n",
                        runS(), chassis.getPose().x, chassis.getPose().y, goalX, spotY,
                        std::remainder(chassis.getPose().theta, 360.0f));
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        } else {
        turnToPointFast(goalX, spotY, RETURN_TURN_TIMEOUT_MS);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // chained: no hard stop between the drive, turn and drive in
        chassis.moveToPoint(goalX, spotY, PIN34_LINEUP_TIMEOUT_MS,
                            {.forwards = true, .maxSpeed = gentleLineUp ? PIN4_LINEUP_MAX_SPEED : 127.0f,
                             .minSpeed = PIN34_LINEUP_MIN_SPEED, .earlyExitRange = PIN34_LINEUP_EXIT_IN});
        chassis.waitUntilDone();
        const lemlib::Pose atSpot = chassis.getPose();
        chassis.turnToHeading(GOAL3_THETA, PIN34_LINEUP_TURN_TIMEOUT_MS,
                              {.maxSpeed = gentleLineUp ? PIN4_LINEUP_TURN_MAX_SPEED : 127.0f});
        while (chassis.isInMotion() &&
               std::fabs(lemlib::angleError(GOAL3_THETA, chassis.getPose().theta, false)) > FAST_TURN_EXIT_DEG &&
               !stopAsked())
            pros::delay(10);
        chassis.cancelMotion();
        chassis.waitUntilDone();
        // pin 4: rolls on coasting into the smooth drive in (HOLD stopped it dead here and it rocked)
        if (!(gentleLineUp && PIN4_SMOOTH_IN)) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        runlog::print("[auton t=%.1fs] pin 3/4: lined up at (%.1f, %.1f) (spot (%.1f, %.1f)), heading %.1f after the "
                    "turn\n", runS(), atSpot.x, atSpot.y, goalX, spotY,
                    std::remainder(chassis.getPose().theta, 360.0f));
        } // (end of the stop-and-turn line-up, PIN34_LINEUP_SMOOTH false)
    } else {
        turnToPointFast(goalX, goalY, RETURN_TURN_TIMEOUT_MS); // ends within 3 deg, not settled (2026-11-30)
    }
    if (gentleLineUp && PIN4_SMOOTH_IN && PIN34_LINE_UP) {
        straightInScore("pin 4", GOAL3_THETA, PIN4_IN_IN, PIN4_IN_POWER, PIN4_IN_END_POWER, PIN4_IN_EASE_IN,
                        PIN4_IN_RAMP_PER_TICK, PIN4_IN_TIMEOUT_MS, liftDeg, LIFT_PERCENT, closedAt, floorDeg);
    } else {
    liftDrive(liftDeg, goalX, goalY, GOAL3_THETA, RETURN_TO_GOAL3_TIMEOUT_MS, closedAt, maxSpeed, LIFT_PERCENT,
              allTheWay ? ALL_THE_WAY_EXIT_IN : POSE_EXIT_WITHIN_IN, floorDeg, earlyIn, stallWaitMs,
              pushOnIn, 0.6, slowWithinIn, slowSpeed);
    }
    finishScore();
}

// backIn: how far straight back out of the loader (pins 5-7 GOAL5_STRAIGHT_BACK_SHORT_IN, pin 8 GOAL5_STRAIGHT_BACK_IN)
// intakeStopsOnLift: motors 14/16 stop as the lift starts (pin 5). Pins 6-8 pass false, with stopIntake false: their
// intake runs the normal CLAW_INTAKE_AFTER_MS after the grab, as pins 1-4's, stopped by liftDrive (2026-11-30)
// Goal 2's side-face moves (2026-12-02): full speed until GOAL5_SIDE_SLOW_IN from the point, then the same move again
// at GOAL5_SIDE_SLOW_SPEED, and waited for until LemLib settles on it (its own exit ranges): no chaining, for accuracy
// while the approach is being tried (it overshot at full speed with an early exit). theta NAN: moveToPoint, otherwise
// moveToPose ending facing theta. `eachTick` runs every 10 ms until the robot stops
// chain (2026-12-02): end once within GOAL5_SIDE_CHAIN_EXIT_IN of the point instead of waiting for LemLib to settle
void goal5SideMove(float x, float y, float theta, bool forwards, int timeoutMs,
                   const std::function<void()>& eachTick = nullptr, bool chain = false) {
    const float exitIn = chain ? GOAL5_SIDE_CHAIN_EXIT_IN : 0;
    const lemlib::Pose to(x, y);
    auto start = [&](float maxSpeed) {
        if (std::isnan(theta)) chassis.moveToPoint(x, y, timeoutMs, {.forwards = forwards, .maxSpeed = maxSpeed});
        else chassis.moveToPose(x, y, theta, timeoutMs, {.forwards = forwards, .maxSpeed = maxSpeed});
    };
    if (chassis.getPose().distance(to) <= GOAL5_SIDE_SLOW_IN) {
        start(GOAL5_SIDE_SHORT_SPEED);
        while (chassis.isInMotion() && chassis.getPose().distance(to) > exitIn && !stopAsked()) {
            if (eachTick) eachTick();
            pros::delay(10);
        }
        chassis.cancelMotion();
        chassis.waitUntilDone();
        return;
    }
    start(127);
    while (chassis.isInMotion() && chassis.getPose().distance(to) > GOAL5_SIDE_SLOW_IN && !stopAsked()) {
        if (eachTick) eachTick();
        pros::delay(10);
    }
    if (chassis.isInMotion() && !stopAsked()) {
        chassis.cancelMotion();
        chassis.waitUntilDone();
        start(GOAL5_SIDE_SLOW_SPEED);
    }
    while (chassis.isInMotion() && chassis.getPose().distance(to) > exitIn && !stopAsked()) {
        if (eachTick) eachTick();
        pros::delay(10);
    }
    chassis.cancelMotion();
    chassis.waitUntilDone();
}

// slowStartIn > 0: the first that many inches of the back-up at slowStartSpeed (pin 5)
// sideTheta: the heading to turn to at the turn spot (pin 5: PIN5_SIDE_THETA)
void backOntoGoal5Line(bool stopIntake = true, double liftDeg = -1, float backIn = GOAL5_STRAIGHT_BACK_IN,
                       bool intakeStopsOnLift = true, float slowStartIn = 0, int slowStartSpeed = 127,
                       int liftPct = LIFT_PERCENT, float sideTheta = GOAL5_SIDE_THETA) {
    goal5SideThetaNow = sideTheta;
    const lemlib::Pose from = chassis.getPose();
    bool lifted = liftDeg < 0;
    if (GOAL5_SIDE_FACE) {
        // (2026-12-02) straight back along 90 to the turn spot, lifting once LIFT_AFTER_BACK_IN out, then turn to
        // face the side face (GOAL5_SIDE_FACE's note). backIn is not used: the turn spot is measured from the grab
        goal5SideGrabEnd = from;
        if (std::isnan(goal5SideLineY)) goal5SideLineY = from.y;
        if (std::isnan(goal5SideLineX)) goal5SideLineX = from.x;
        // on pin 5's line (goal5SideLineY), not the y this grab ended at (2026-12-03): with the grab's own y, a grab
        // ending 1.8 in off carried the whole next cycle 1.8 in off, and the drive back couldn't steer it out
        const lemlib::Pose spot((GOAL5_SIDE_BACK_FROM_PIN5_X ? goal5SideLineX : from.x) - GOAL5_SIDE_BACK_IN,
                                goal5SideLineY + GOAL5_SIDE_BACK_LEFT_IN);
        auto liftOnTheWay = [&] {
            if (!lifted && chassis.getPose().distance(from) >= LIFT_AFTER_BACK_IN &&
                !macros::isRunning(macros::Macro::ResetAll)) {
                cascade.move_absolute(liftDeg, subsystems::rpm(liftPct));
                if (intakeStopsOnLift) xMotors.brake();
                lifted = true;
            }
        };
        if (GOAL5_SIDE_BACK_HOLD_90) {
            // (2026-12-03) straight back held on 90, correcting the heading while it drives: a grab that ended twisted
            // (pin 5 at 109 deg after touching the loader) backed off along its own heading with LemLib's move to the
            // point, ended 6 in off the turn spot and hit goal 2. Full speed, GOAL5_SIDE_SLOW_SPEED for the last
            // GOAL5_SIDE_SLOW_IN, chained into the turn GOAL5_SIDE_CHAIN_EXIT_IN short of the spot's x
            const std::uint32_t backStart = pros::millis();
            const float stopAtX =
                spot.x + (GOAL5_SIDE_BACK_CHAINED ? GOAL5_SIDE_CHAINED_EARLY_IN : GOAL5_SIDE_CHAIN_EXIT_IN);
            while (!stopAsked() && chassis.getPose().x > stopAtX &&
                   pros::millis() - backStart < GOAL5_SIDE_BACK_TIMEOUT_MS) {
                liftOnTheWay();
                const bool slow = !GOAL5_SIDE_BACK_CHAINED && chassis.getPose().x <= spot.x + GOAL5_SIDE_BACK_SLOW_IN;
                const bool starting = chassis.getPose().distance(from) < slowStartIn;
                const int power = -static_cast<int>(slow ? GOAL5_SIDE_BACK_SLOW_SPEED : starting ? slowStartSpeed : 127);
                // steered back onto pin 5's line (spot.y) as it reverses (2026-12-03): held on 90 alone it kept each
                // grab's sideways miss (y 43.5, 40.4, 38.0 against the line's 43.5), ended in front of goal 2 instead
                // of beside it, and hit it turning. Backing up facing 90, a heading past 90 (clockwise) moves it +y
                const float lineOff = spot.y - chassis.getPose().y; // + = short of the line (toward goal 2)
                const float want = PIN3_THETA + std::clamp(lemlib::radToDeg(std::atan2(lineOff, GOAL5_SIDE_BACK_LOOKAHEAD_IN)),
                                                           -GOAL5_SIDE_BACK_MAX_LEAN_DEG, GOAL5_SIDE_BACK_MAX_LEAN_DEG);
                const float off = lemlib::angleError(want, chassis.getPose().theta, false); // + = turn clockwise
                const int turn = static_cast<int>(
                    std::clamp(off * GOAL5_SIDE_HELD_KP, -GOAL5_SIDE_HELD_MAX_TURN, GOAL5_SIDE_HELD_MAX_TURN));
                leftMotors.move(power + turn);
                rightMotors.move(power - turn);
                pros::delay(10);
            }
            // braked (HOLD), not let go: with move(0) it coasted on back through the turn, too far (2026-12-03).
            // GOAL5_SIDE_BACK_CHAINED: let go on purpose, GOAL5_SIDE_CHAINED_EARLY_IN early, rolling into the turn
            chassis.setBrakeMode(GOAL5_SIDE_BACK_CHAINED ? pros::E_MOTOR_BRAKE_COAST : pros::E_MOTOR_BRAKE_HOLD);
            if (!GOAL5_SIDE_BACK_CHAINED) {
                leftMotors.brake();
                rightMotors.brake();
            }
        } else {
            goal5SideMove(spot.x, spot.y, NAN, false, GOAL5_SIDE_BACK_TIMEOUT_MS, liftOnTheWay, true); // chained (2026-12-02)
        }
        if (!lifted && !stopAsked()) {
            while (macros::isRunning(macros::Macro::ResetAll) && !stopAsked()) pros::delay(10);
            cascade.move_absolute(liftDeg, subsystems::rpm(liftPct));
            if (intakeStopsOnLift) xMotors.brake();
        }
        if (stopIntake) xMotors.brake();
        const lemlib::Pose atSpot = chassis.getPose();
        if (!stopAsked()) {
            // chained (2026-12-02): ends once within GOAL5_FAST_TURN_EXIT_DEG, and the drive in (a moveToPoint along
            // GOAL5_SIDE_THETA) steers the rest. (Settled, then an exact turn to within EXACT_TURN_DEG, was used the
            // same day: LemLib's turn was already within 0.5 deg, the exact turn only cost 80 ms)
            const std::uint32_t turnStart = pros::millis();
            // (2026-12-07) at GOAL5_SIDE_TURN_MIN_SPEED at least, ending within GOAL5_SIDE_TURN_EXIT_DEG (0 = as before)
            const float exitDeg = GOAL5_SIDE_TURN_MIN_SPEED > 0 ? GOAL5_SIDE_TURN_EXIT_DEG : GOAL5_FAST_TURN_EXIT_DEG;
            if (GOAL5_SIDE_TURN_MIN_SPEED > 0)
                chassis.turnToHeading(goal5SideThetaNow, GOAL5_SIDE_TURN_TIMEOUT_MS,
                                      {.direction = lemlib::AngularDirection::CW_CLOCKWISE,
                                       .minSpeed = GOAL5_SIDE_TURN_MIN_SPEED, .earlyExitRange = exitDeg});
            else
            chassis.turnToHeading(goal5SideThetaNow, GOAL5_SIDE_TURN_TIMEOUT_MS,
                                  {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
            while (chassis.isInMotion() &&
                   std::fabs(lemlib::angleError(goal5SideThetaNow, chassis.getPose().theta, false)) > exitDeg &&
                   !stopAsked())
                pros::delay(10);
            chassis.cancelMotion();
            chassis.waitUntilDone();
            runlog::print("[auton t=%.1fs] goal 2's side: the turn to %.1f took %lu ms\n", runS(), goal5SideThetaNow,
                          static_cast<unsigned long>(pros::millis() - turnStart));
        }
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD); // (COAST through the chained turn)
        goal5SideTurnSpot = chassis.getPose();
        runlog::print("[auton t=%.1fs] to goal 2's side: from (%.1f, %.1f) heading %.1f, backed to (%.1f, %.1f) "
                    "(spot (%.1f, %.1f)), at (%.1f, %.1f) heading %.1f after the turn\n", runS(), from.x, from.y,
                    from.theta, atSpot.x, atSpot.y, spot.x, spot.y, goal5SideTurnSpot.x, goal5SideTurnSpot.y,
                    goal5SideTurnSpot.theta);
        return;
    }
    driveBack(backIn, GOAL5_STRAIGHT_BACK_TIMEOUT_MS, [&] {
        if (!lifted && !macros::isRunning(macros::Macro::ResetAll)) {
            cascade.move_absolute(liftDeg, subsystems::rpm(liftPct));
            if (intakeStopsOnLift) xMotors.brake(); // and the intake stops as the lift starts up (pin 5, 2026-11-30)
            lifted = true;
        }
    }, lifted ? 0 : LIFT_AFTER_BACK_IN);
    if (stopIntake) xMotors.brake();
    const float hBack = chassis.getPose().theta;
    // then the turn the way pins 3 and 4 turn to their goal: LemLib's turnToPoint at the goal's point, the short way,
    // waited for (2026-11-30). (Before, the same day: forced counter-clockwise, ended within GOAL5_TURN_EXIT_DEG, then
    // an exact turn.) The short way is clockwise here (about 150), so the turn back toward the loader after the goal
    // goes counter-clockwise (wallPinCycle): each cycle still nets about 0 turning and the odometry's sideways error
    // per turn cancels
    // (2026-11-30) turn to face a point on goal 2's line GOAL5_STAGE_IN short of the goal, drive forwards to it, turn
    // to face the goal (270) there, and the move in (liftDrive) finishes from there, already on the line and square.
    // (Turning to face the goal and one move all the way there, ending facing 270, was used before the same day: it
    // crossed about 11 in sideways and arrived 6-8 deg twisted)
    const lemlib::Pose stage(GOAL5_X + GOAL5_STAGE_IN, GOAL5_Y);
    // faster (2026-11-30): each turn ends once within GOAL5_FAST_TURN_EXIT_DEG instead of waiting for LemLib to settle
    // (200-500 ms each), and the drive to the spot ends GOAL5_STAGE_EXIT_IN from it; the drive after each corrects the rest
    auto turnToFast = [](float tx, float ty) {
        chassis.turnToPoint(tx, ty, PIN5_GOAL_TURN_TIMEOUT_MS);
        auto off = [tx, ty] {
            const lemlib::Pose p = chassis.getPose();
            return std::fabs(lemlib::angleError(lemlib::radToDeg(std::atan2(tx - p.x, ty - p.y)), p.theta, false));
        };
        while (chassis.isInMotion() && off() > GOAL5_FAST_TURN_EXIT_DEG && !stopAsked()) pros::delay(10);
        chassis.cancelMotion();
        chassis.waitUntilDone();
    };
    if (!GOAL5_CURVED_APPROACH) {
        // (2026-12-02) turn, straight to the square-up spot, turn to 270 (GOAL5_CURVED_APPROACH's note)
        const lemlib::Pose spot(GOAL5_CONTACT_X + GOAL5_SQUARE_UP_IN, GOAL5_Y);
        turnToFast(spot.x, spot.y);
        const float hTurn = chassis.getPose().theta;
        chassis.moveToPoint(spot.x, spot.y, GOAL5_STAGE_TIMEOUT_MS, {.forwards = true});
        while (chassis.isInMotion() && chassis.getPose().distance(spot) > GOAL5_SPOT_EXIT_IN && !stopAsked())
            pros::delay(10);
        chassis.cancelMotion();
        chassis.waitUntilDone();
        const lemlib::Pose atSpot = chassis.getPose();
        if (!stopAsked()) {
            chassis.turnToHeading(GOAL5_THETA, PIN5_GOAL_TURN_TIMEOUT_MS);
            chassis.waitUntilDone();
        }
        runlog::print("[auton t=%.1fs] back to goal 2: heading %.0f at the start, %.0f after backing straight, %.0f after "
                    "the turn (turned %+.0f), at (%.1f, %.1f) after the drive to the square-up spot (%.1f, %.1f), "
                    "heading %.1f after the turn to the goal\n", runS(), from.theta, hBack, hTurn, hTurn - hBack,
                    atSpot.x, atSpot.y, spot.x, spot.y, chassis.getPose().theta);
        return;
    }
    // (2026-11-30) one curved move to the halfway spot that arrives already facing the goal (270), still rolling
    // (LemLib's minSpeed), handing straight over to the drive in (liftDrive): no stop and no turn on the spot at the
    // spot. (Before, the same day: a straight drive to the spot, then a turn there to face the goal.) First a turn to
    // face where that curve steers as it starts (GOAL5_STAGE_LEAD x the distance behind the spot along 270), so it
    // doesn't begin with a swing
    {
        const lemlib::Pose p = chassis.getPose();
        const float d = std::hypot(stage.x - p.x, stage.y - p.y);
        const float h = lemlib::degToRad(GOAL5_THETA);
        turnToFast(stage.x - GOAL5_STAGE_LEAD * d * std::sin(h), stage.y - GOAL5_STAGE_LEAD * d * std::cos(h));
    }
    const float hTurn1 = chassis.getPose().theta;
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.moveToPose(stage.x, stage.y, GOAL5_THETA, GOAL5_STAGE_TIMEOUT_MS,
                       {.forwards = true, .lead = GOAL5_STAGE_LEAD, .minSpeed = GOAL5_STAGE_MIN_SPEED,
                        .earlyExitRange = GOAL5_STAGE_EXIT_RANGE}); // (it ends on GOAL5_STAGE_EXIT_IN below)
    while (chassis.isInMotion() && chassis.getPose().distance(stage) > GOAL5_STAGE_EXIT_IN &&
           chassis.getPose().x > stage.x && !stopAsked())
        pros::delay(10);
    chassis.cancelMotion();
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    runlog::print("[auton t=%.1fs] back to goal 2: heading %.0f at the start, %.0f after backing straight, %.0f after the "
                "turn (turned %+.0f), at (%.1f, %.1f) %.0f after the curve to the halfway spot\n", runS(), from.theta,
                hBack, hTurn1, hTurn1 - hBack, chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
}

lemlib::Pose goal5Target() {
    if (!GOAL5_SIDE_FACE) return lemlib::Pose(GOAL5_X, GOAL5_Y, GOAL5_DRIVE_THETA);
    if (GOAL5_FIXED_POINT) return lemlib::Pose(GOAL5_FIXED_X, GOAL5_FIXED_Y, GOAL5_FIXED_THETA);
    const float h = lemlib::degToRad(goal5SideThetaNow);
    const float in = GOAL5_SIDE_IN + GOAL5_PAST_CONTACT_IN + GOAL5_SIDE_AIM_FORWARD_IN;
    // forward along h is (sin h, cos h); the robot's right is (cos h, -sin h)
    return lemlib::Pose(goal5SideTurnSpot.x + in * std::sin(h) + GOAL5_SIDE_AIM_RIGHT_IN * std::cos(h),
                        goal5SideTurnSpot.y + in * std::cos(h) - GOAL5_SIDE_AIM_RIGHT_IN * std::sin(h),
                        GOAL5_SIDE_IN_WITH_HEADING ? goal5SideThetaNow : NAN);
}

void straightInScore(const char* what, float heading, float inIn, int power, int endPower, float easeIn,
                     int rampPerTick, int timeoutMs, double liftDeg, int liftPct, std::uint32_t closedAt,
                     double floorDeg, float lineX, float lineY, int settleMs, bool holdStill) {
    // lineX/lineY set (pin 4's curve): steer onto the line through that point along `heading`, and end ("got there")
    // once level with the point instead of after inIn
    const bool onLine = !std::isnan(lineX);
    const float hRad = lemlib::degToRad(heading);
    scoreFloorDeg = floorDeg;
    while (macros::isRunning(macros::Macro::ResetAll) && !stopAsked()) pros::delay(10);
    cascade.move_absolute(liftDeg, subsystems::rpm(liftPct));
    const lemlib::Pose from = chassis.getPose();
    float out = rampPerTick > 0 ? 0.0f : static_cast<float>(power); // the power sent, ramped up from 0
    const std::uint32_t start = pros::millis();
    int stillMs = 0;
    constexpr int STUCK_SLOTS = SCORE_STUCK_WINDOW_MS / 10;
    float stuckX[STUCK_SLOTS] = {}, stuckY[STUCK_SLOTS] = {};
    int stuckSlot = 0, stuckFilled = 0;
    const char* why = "timed out";
    char trace[480] = ""; // pin 4's curve (PIN4_TRACE_EVERY_MS)
    int traceLen = 0;
    std::uint32_t traceNextMs = 0;
    while (!stopAsked() && pros::millis() - start < static_cast<std::uint32_t>(timeoutMs)) {
        const lemlib::Pose now = chassis.getPose();
        const float gone = now.distance(from);
        // along the line: + = past the point; side: + = right of the line (the robot's right facing `heading`)
        const float past = (now.x - lineX) * std::sin(hRad) + (now.y - lineY) * std::cos(hRad);
        const float side = (now.x - lineX) * std::cos(hRad) - (now.y - lineY) * std::sin(hRad);
        if (onLine ? past >= 0 : gone >= inIn) {
            why = "got there";
            break;
        }
        const bool still = std::fabs(leftMotors.get_actual_velocity()) < SCORE_STALL_RPM &&
                           std::fabs(rightMotors.get_actual_velocity()) < SCORE_STALL_RPM;
        stillMs = still && pros::millis() - start >= SCORE_STALL_IGNORE_MS ? stillMs + 10 : 0;
        const lemlib::Pose then(stuckX[stuckSlot], stuckY[stuckSlot]);
        stuckX[stuckSlot] = now.x;
        stuckY[stuckSlot] = now.y;
        stuckSlot = (stuckSlot + 1) % STUCK_SLOTS;
        if (stuckFilled < STUCK_SLOTS) stuckFilled++;
        const bool stuck = stuckFilled == STUCK_SLOTS && pros::millis() - start >= SCORE_STALL_IGNORE_MS &&
                           now.distance(then) < SCORE_STUCK_MOVE_IN;
        if (stillMs >= SCORE_STALL_MS || stuck) {
            why = "stalled";
            break;
        }
        if (pros::millis() - closedAt >= AUTON_INTAKE_AFTER_GRAB_MS) xMotors.brake();
        const float want = onLine ? heading - std::clamp(side * PIN4_CURVE_DEG_PER_IN, -PIN4_CURVE_MAX_DEG,
                                                          PIN4_CURVE_MAX_DEG)
                                  : heading;
        const float off = lemlib::angleError(want, now.theta, false); // + = turn clockwise
        if (onLine && pros::millis() - start >= traceNextMs && traceLen < static_cast<int>(sizeof(trace)) - 40) {
            traceLen += std::snprintf(trace + traceLen, sizeof(trace) - traceLen, " %lu:(%.1f,%.1f)%+.0f/%+.0f",
                                      static_cast<unsigned long>(pros::millis() - start), now.x, now.y,
                                      lemlib::angleError(now.theta, heading, false),
                                      lemlib::angleError(want, heading, false));
            traceNextMs += PIN4_TRACE_EVERY_MS;
        }
        const float maxTurn = onLine ? static_cast<float>(PIN4_CURVE_MAX_TURN) : 30.0f;
        const int turn = static_cast<int>(std::clamp(off * GOAL5_IN_KP, -maxTurn, maxTurn));
        // wanted: power, eased linearly down to endPower over the last easeIn; the power sent climbs to it at most
        // rampPerTick per 10 ms and follows it down (the ease is already gradual)
        float wantPower = static_cast<float>(power);
        const float left = inIn - gone;
        if (easeIn > 0 && left < easeIn) wantPower = endPower + (power - endPower) * std::max(0.0f, left) / easeIn;
        out = rampPerTick > 0 && wantPower > out ? std::min(wantPower, out + rampPerTick) : wantPower;
        leftMotors.move(static_cast<int>(out) + turn);
        rightMotors.move(static_cast<int>(out) - turn);
        pros::delay(10);
    }
    runlog::print("[auton t=%.1fs] %s: straight in %.1f in held on %.1f, %s at (%.1f, %.1f) heading %.1f, %lu ms\n",
                runS(), what, chassis.getPose().distance(from), heading, why, chassis.getPose().x, chassis.getPose().y,
                std::remainder(chassis.getPose().theta, 360.0f), static_cast<unsigned long>(pros::millis() - start));
    if (onLine)
        runlog::print("[auton t=%.1fs] %s path, ms:(x,y) then deg clockwise of %.0f it points/aims (line x %.1f):%s\n",
                    runS(), what, heading, lineX, trace);
    // holdStill (pin 4, 2026-12-04): braked, settling settleMs before the score starts, and held still while it places
    // (pushing on at GOAL5_IN_PUSH_POWER while the lift came down from ~1175, straight after the hit, knocked the
    // whole stack over)
    if (holdStill) {
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        leftMotors.brake();
        rightMotors.brake();
        const std::uint32_t settleStart = pros::millis();
        while (pros::millis() - settleStart < static_cast<std::uint32_t>(settleMs) && !stopAsked()) pros::delay(10);
    } else {
        // score, pushing gently on until the claw opens (and for settleMs before it starts: pin 5, 2026-12-04)
        leftMotors.move(GOAL5_IN_PUSH_POWER);
        rightMotors.move(GOAL5_IN_PUSH_POWER);
        const std::uint32_t settleStart = pros::millis();
        while (pros::millis() - settleStart < static_cast<std::uint32_t>(settleMs) && !stopAsked()) pros::delay(10);
    }
    startScore();
    const std::uint32_t pushStart = pros::millis();
    while (!subsystems::clawOpen() && macros::isBusy() && pros::millis() - pushStart < GOAL5_IN_PUSH_MAX_MS &&
           !stopAsked())
        pros::delay(10);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    leftMotors.brake();
    rightMotors.brake();
    scoreFloorDeg = macros::NO_PLACE_FLOOR;
}
void goal5StraightIn(double liftDeg, int liftPct, std::uint32_t closedAt, double floorDeg, int settleMs = 0) {
    straightInScore("goal 2", goal5SideThetaNow, GOAL5_IN_IN, GOAL5_IN_POWER, GOAL5_IN_POWER, 0, 0,
                    GOAL5_IN_TIMEOUT_MS, liftDeg, liftPct, closedAt, floorDeg, NAN, NAN, settleMs);
}

// easeIn (goal 2's grabs, 2026-12-03): instead of full power until STRAIGHT_IN_SLOW_MM, the power eases down from
// STRAIGHT_IN_POWER at STRAIGHT_IN_EASE_FROM_MM to STRAIGHT_IN_SLOW_POWER at STRAIGHT_IN_SLOW_MM as the pin gets closer
// asPin5 (pin 9, PIN9_AS_PIN5): grabs as pin 5 does, the lift fully down (CASCADE_MIN) instead of at B's height, and
// the drive stopped dead (HOLD) the moment the sensor catches the pin
// maxMs > 0: gives up after that instead of STRAIGHT_IN_MAX_MS (the long drive from goal 2, GOAL5_RETURN_STRAIGHT_TO_PIN)
// lineY set: steers onto the line y = lineY along `heading` (facing 90: + y is the robot's left), until the claw
// sensor sees the pin (GOAL5_RETURN_STEER_Y)
// slowToX set: slows by distance before that x too (LOADER_EASE_*, 2026-12-06)
std::uint32_t straightInGrab(const char* what, float heading, float maxIn, bool easeIn, bool asPin5, int maxMs,
                             float lineY, float slowToX) {
    while (macros::isRunning(macros::Macro::PlaceRelease)) pros::delay(10);
    // it rode on the bottom up to here (LIFT_DOWN_WHILE_DRIVING, 2026-12-02)
    liftToLoad(asPin5 ? subsystems::CASCADE_MIN : AUTON_LOAD_DEG);
    subsystems::setClaw(true);
    xMotors.move_velocity(subsystems::rpm(100));
    const std::uint32_t start = pros::millis();
    const lemlib::Pose from = chassis.getPose();
    bool caught = false;
    std::int32_t mm = 0;
    // (2026-12-04) where the heading goes under 90: the heading when the sensor first sees the pin (STRAIGHT_IN_SLOW_MM)
    // and the lowest and highest on the way in
    float seenTheta = NAN, lowTheta = 999, highTheta = -999;
    float easedFromX = NAN; // where the slow-down by distance first held the power down (LOADER_EASE_*)
    lastCatch.valid = false; // (for anchorOnPin: set where the claw catches the pin)
    const int giveUpMs = maxMs > 0 ? maxMs : STRAIGHT_IN_MAX_MS;
    while (!stopAsked() && pros::millis() - start < giveUpMs &&
           chassis.getPose().distance(from) < maxIn) {
        mm = clawSensor.get_distance();
        {
            const float th = std::remainder(chassis.getPose().theta, 360.0f);
            lowTheta = std::min(lowTheta, th);
            highTheta = std::max(highTheta, th);
            if (std::isnan(seenTheta) && mm > 0 && mm <= STRAIGHT_IN_SLOW_MM) seenTheta = th;
        }
        // (2026-12-06) and not under PIN12_CATCH_MIN_MM: in the 13:00 run pin 3's grab "caught the pin" 1.8 in in on
        // a reading of 1 mm, the claw closed on nothing and pin 3 was never picked up (the same false reading as at
        // pin 1). Real catches here read 61 to 89 mm
        if (pros::millis() - start >= PIN3_CATCH_AFTER_MS && mm >= PIN12_CATCH_MIN_MM &&
            mm <= subsystems::CLAW_CATCH_MM) {
            caught = true;
            lastCatch = {true, chassis.getPose(), static_cast<int>(mm)};
            if (asPin5) { // stop dead at once, as pin 5's stopOnPin
                chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
                leftMotors.brake();
                rightMotors.brake();
                grabClose();
            }
            break;
        }
        float want = heading;
        if (!std::isnan(lineY) && std::isnan(seenTheta)) {
            // the robot's right of the line, in: (x, y) . (cos h, -sin h) relative to the line
            const float side = -(chassis.getPose().y - lineY) * std::sin(lemlib::degToRad(heading));
            want = heading - std::clamp(side * GOAL5_RETURN_STEER_DEG_PER_IN, -GOAL5_RETURN_STEER_MAX_DEG,
                                        GOAL5_RETURN_STEER_MAX_DEG);
        }
        const float off = lemlib::angleError(want, chassis.getPose().theta, false); // + = turn clockwise
        const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
        // fast until the pin shows up on the claw sensor (STRAIGHT_IN_SLOW_MM), then gentle for the catch: at speed
        // the robot carried on into the cup after the claw closed and knocked pins out of their cups (2026-11-30)
        // (2026-12-06) the long trips back from goal 2 (slowToX set: pins 6 to 9) top out at LOADER_RETURN_MAX_POWER
        const int top = std::isnan(slowToX) ? STRAIGHT_IN_POWER : LOADER_RETURN_MAX_POWER;
        int power = (mm > 0 && mm <= STRAIGHT_IN_SLOW_MM) ? STRAIGHT_IN_SLOW_POWER : top;
        if (easeIn && mm > STRAIGHT_IN_SLOW_MM && mm < STRAIGHT_IN_EASE_FROM_MM)
            power = STRAIGHT_IN_SLOW_POWER + (top - STRAIGHT_IN_SLOW_POWER) * (mm - STRAIGHT_IN_SLOW_MM) /
                                                 (STRAIGHT_IN_EASE_FROM_MM - STRAIGHT_IN_SLOW_MM);
        if (!std::isnan(slowToX) && LOADER_EASE_FROM_IN > LOADER_EASE_TO_IN) {
            const float toGo = slowToX - chassis.getPose().x;
            const float part = std::clamp((toGo - LOADER_EASE_TO_IN) / (LOADER_EASE_FROM_IN - LOADER_EASE_TO_IN),
                                          0.0f, 1.0f);
            const int eased = STRAIGHT_IN_SLOW_POWER +
                              static_cast<int>((top - STRAIGHT_IN_SLOW_POWER) * part);
            if (eased < power) {
                power = eased;
                if (std::isnan(easedFromX)) easedFromX = chassis.getPose().x;
            }
        }
        leftMotors.move(power + turn);
        rightMotors.move(power - turn);
        pros::delay(10);
    }
    grabClose();
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    runlog::print("[auton t=%.1fs] %s: straight in %.1f in held on %.1f (started at %.1f, ended at %.1f), %s, sensor "
                "%d mm\n", runS(), what, chassis.getPose().distance(from), heading,
                std::remainder(from.theta, 360.0f), std::remainder(chassis.getPose().theta, 360.0f), caught ? "caught the pin" : "timed out, closed anyway",
                static_cast<int>(mm));
    runlog::print("[auton t=%.1fs] %s: heading when the sensor saw the pin %.1f, lowest %.1f, highest %.1f on the way in, "
                "y %.1f -> %.1f (steered to y %.1f)\n", runS(), what, seenTheta, lowTheta, highTheta, from.y,
                chassis.getPose().y, lineY);
    if (!std::isnan(slowToX))
        runlog::print("[auton t=%.1fs] %s: slowed by distance from x %.1f, ended at x %.1f (the last grab ended at x %.1f), "
                    "%lu ms for the drive in\n", runS(), what, easedFromX, chassis.getPose().x, slowToX,
                    static_cast<unsigned long>(pros::millis() - start));
    return pros::millis();
}

// From just after scoring at the fifth goal: back to the third-pin spot, grab a pin there, and back to the fifth goal to
// score it at GOAL2_LIFT_DEG. (Written for the sixth pin, then used again for a seventh and an eighth.)
// liftAfterDeg >= 0: once the scoring motion has completely finished, lift back up to this (B's reset still comes
// after, on the next back-up)
// grabOnly: stop once the pin is grabbed (2026-11-30, pin 7 while the rest is tested)
// cycle: 0 for pin 6, 1 for pin 7, 2 for pin 8: the pin's line is moved PIN68_Y_PER_CYCLE to the robot's left per cycle
void wallPinCycle(double scoreDeg, double liftAfterDeg = -1, double floorDeg = macros::NO_PLACE_FLOOR,
                  bool grabOnly = false, int cycle = 0, float slowWithinIn = 0, float slowSpeed = 127,
                  float backOutIn = GOAL5_STRAIGHT_BACK_SHORT_IN, float grabMaxIn = STRAIGHT_IN_MAX_IN,
                  int settleMs = 0) {
    // back off the goal (B once clear), face the pin, grab it
    while (macros::isBusy()) pros::delay(10); // the score's outtake is over first: B would cancel it
    // (2026-11-30: backing 12 in and 6 in away from the pins' wall in one drive was tried and taken out: it was
    // the curved drive to the pin that ran into the wall, not the turn)
    // the short path (2026-11-30; the long way, a straight back-up + turn to 90 + one curve with a swing about 60 deg
    // left, was put back for a run the same day and taken out again: too long)
    // backwards PIN6_BACK_IN and PIN6_BACK_TOWARD_LINE_IN toward the pin's line in one drive, B's reset once
    // RESET_AFTER_BACK_IN clear of the goal
    // first straight back off the goal, no turning, so turning away can't knock the stack (2026-11-30)
    if (GOAL5_SIDE_FACE) {
        // (2026-12-02) the way it came: straight back to the turn spot (B's reset once RESET_AFTER_BACK_IN off the
        // goal), counter-clockwise to 90 (the turn there was clockwise), then forwards along the line it backed along
        // to the loader, handed over to the straight grab PIN6_STRAIGHT_LAST_IN before where the last grab ended
        const lemlib::Pose from = chassis.getPose();
        const lemlib::Pose spot = goal5SideTurnSpot;
        bool reset = false;
        // (the turn spot is already GOAL5_SIDE_BACK_LEFT_IN left of pin 5's line: taken off, so pins 6-8 stay PIN68_LEFT_IN left)
        const float returnY = GOAL5_RETURN_ON_LINE ? goal5SideLineY + PIN68_LEFT_IN
                                                   : spot.y - GOAL5_SIDE_BACK_LEFT_IN + PIN68_LEFT_IN;
        auto resetOnTheWay = [&] {
            if (!reset && chassis.getPose().distance(from) >= (grabOnly ? RESET_AFTER_BACK_IN : PIN68_RESET_AFTER_IN)) {
                resetWithLiftDown();
                reset = true;
            }
        };
        if (GOAL5_SIDE_RETURN_SAME_DISTANCE) {
            const float backIn = GOAL5_SIDE_RETURN_BACK_IN > 0 ? GOAL5_SIDE_RETURN_BACK_IN
                                                                : from.distance(spot); // how far the drive in went
            const std::uint32_t backStart = pros::millis();
            while (!stopAsked() && chassis.getPose().distance(from) < backIn &&
                   pros::millis() - backStart < GOAL5_SIDE_RETURN_BACK_TIMEOUT_MS) {
                resetOnTheWay();
                const bool slow = chassis.getPose().distance(from) >= backIn - GOAL5_SIDE_RETURN_SLOW_IN;
                const int power = -static_cast<int>(slow ? GOAL5_SIDE_SLOW_SPEED : 127);
                // the heading it drove in on (the fixed point's, GOAL5_FIXED_THETA, when that is on)
                const float inTheta = GOAL5_FIXED_POINT && !GOAL5_STRAIGHT_IN ? GOAL5_FIXED_THETA : goal5SideThetaNow;
                const float off = lemlib::angleError(inTheta, chassis.getPose().theta, false); // + = clockwise
                const int turn = static_cast<int>(
                    std::clamp(off * GOAL5_SIDE_HELD_KP, -GOAL5_SIDE_HELD_MAX_TURN, GOAL5_SIDE_HELD_MAX_TURN));
                leftMotors.move(power + turn);
                rightMotors.move(power - turn);
                pros::delay(10);
            }
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
            leftMotors.brake();
            rightMotors.brake();
            runlog::print("[auton t=%.1fs] off goal 2: backed %.1f of %.1f in in %lu ms, to (%.1f, %.1f) heading %.1f\n",
                        runS(), chassis.getPose().distance(from), backIn,
                        static_cast<unsigned long>(pros::millis() - backStart), chassis.getPose().x,
                        chassis.getPose().y, std::remainder(chassis.getPose().theta, 360.0f));
        } else {
            goal5SideMove(spot.x, returnY, NAN, false, GOAL5_SIDE_RETURN_BACK_TIMEOUT_MS, resetOnTheWay,
                          true); // chained (2026-12-02); the turn after it, to 90, settles and is made exact
        }
        if (!reset && !stopAsked()) resetWithLiftDown();
        // turned all the way, LemLib settling (2026-12-02: it ended FAST_TURN_EXIT_DEG early, and the drive to the
        // loader after it, to a point, arrived at the grab 5 deg twisted)
        if (!stopAsked()) {
            // (2026-12-02) not chained, but done once within GOAL5_SIDE_TURN_DONE_DEG and nearly stopped
            // (GOAL5_SIDE_TURN_STILL_DEG per 10 ms), instead of LemLib's own settle (within 1 deg for 200 ms, or 3 for
            // 500 ms). (Before, the same day: LemLib's settle and then an exact turn to within EXACT_TURN_DEG; the
            // turns were already within 0.5 deg)
            // (2026-12-04) aimed at pin 5's line (GOAL5_RETURN_STEER_Y): facing 90, +y is the robot's left, so under
            // the line it turns a little past 90 (a smaller heading)
            float turnTo = PIN3_THETA;
            if (GOAL5_RETURN_STEER_Y && GOAL5_RETURN_STRAIGHT_TO_PIN && !std::isnan(goal5SideLineY))
                turnTo = PIN3_THETA - std::clamp((goal5SideLineY - chassis.getPose().y) * GOAL5_RETURN_STEER_DEG_PER_IN,
                                                 -GOAL5_RETURN_STEER_MAX_DEG, GOAL5_RETURN_STEER_MAX_DEG);
            chassis.turnToHeading(turnTo, GOAL5_SIDE_TURN_TIMEOUT_MS,
                                  {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE});
            float last = chassis.getPose().theta;
            while (chassis.isInMotion() && !stopAsked()) {
                pros::delay(10);
                const float now = chassis.getPose().theta;
                const float left = std::fabs(lemlib::angleError(turnTo, now, false));
                if (GOAL5_RETURN_TURN_FAST ? left <= FAST_TURN_EXIT_DEG
                                           : left <= GOAL5_SIDE_TURN_DONE_DEG &&
                                                 std::fabs(now - last) < GOAL5_SIDE_TURN_STILL_DEG)
                    break;
                last = now;
            }
            chassis.cancelMotion();
            chassis.waitUntilDone();
            runlog::print("[auton t=%.1fs] back to the loader: turned to %.2f (target %.1f) at (%.1f, %.1f) (aimed at y "
                        "%.1f)\n", runS(), chassis.getPose().theta, turnTo, chassis.getPose().x, chassis.getPose().y,
                        GOAL5_RETURN_STEER_Y ? goal5SideLineY : returnY);
        }
        // then straight on toward the loader held on 90 by the inertial sensor, as the straight grab drives, until
        // PIN6_STRAIGHT_LAST_IN before where the last grab ended, and on into the grab without stopping (2026-12-02:
        // a drive to that point ending facing 90, stopped there, was tried the same day: it waited there)
        const lemlib::Pose end = goal5SideGrabEnd;
        liftToLoad(); // B's reset is over and the lift on its way up first, so the grab below doesn't wait mid-drive
        if (GOAL5_RETURN_STRAIGHT_TO_PIN) {
            // nothing here: the grab below drives the whole way from the turn (GOAL5_RETURN_STRAIGHT_TO_PIN)
        } else if (GOAL5_SIDE_RETURN_POSE && !stopAsked()) {
            // (2026-12-02) LemLib's move to a pose: onto pin 5's line (goal5SideLineY) and facing 90 together, aimed at
            // where the last grab ended and handed over to the grab, still rolling, PIN6_STRAIGHT_LAST_IN short of it.
            // Held on 90 alone kept the heading but the grabs walked 2 in right a cycle (y 55.4, 53.2, 51.3; pin 8
            // missed); steered onto the line by heading alone, they started 4-6 deg twisted. The same move waited for
            // to settle at the hand-over point started the grabs at y 56.1 heading 89.9, but stopped there
            chassis.moveToPose(end.x, goal5SideLineY + PIN68_LEFT_IN, PIN3_THETA, TO_PIN6_TIMEOUT_MS,
                               {.forwards = true, .lead = PIN6_LEAD});
            while (chassis.isInMotion() && chassis.getPose().x < end.x - PIN6_STRAIGHT_LAST_IN && !stopAsked())
                pros::delay(10);
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // rolls on into the grab instead of braking
            chassis.cancelMotion();
            chassis.waitUntilDone();
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        }
        const std::uint32_t heldStart = pros::millis();
        while (!GOAL5_RETURN_STRAIGHT_TO_PIN && !GOAL5_SIDE_RETURN_POSE && !stopAsked() &&
               chassis.getPose().x < end.x - PIN6_STRAIGHT_LAST_IN &&
               pros::millis() - heldStart < GOAL5_SIDE_HELD_TIMEOUT_MS) {
            // steered onto the grabs' line (goal5SideLineY): facing 90 the robot's left is +y, so short of the line
            // (y below it) it heads a little left of 90 (less than 90), at a point GOAL5_SIDE_LINE_LOOKAHEAD_IN ahead
            // GOAL5_SIDE_STEER_TO_LINE false (2026-12-02): held on 90 all the way. Steering onto the line leaned the robot
            // up to 15 deg and the grabs started 4-6 deg twisted (84.5-86.3) though the turn had left it within 1.2
            const bool square = !GOAL5_SIDE_STEER_TO_LINE ||
                                chassis.getPose().x >= end.x - PIN6_STRAIGHT_LAST_IN - GOAL5_SIDE_SQUARE_LAST_IN;
            const float lineOff = square ? 0 : goal5SideLineY + PIN68_LEFT_IN - chassis.getPose().y;
            const float want = PIN3_THETA - std::clamp(lemlib::radToDeg(std::atan2(lineOff, GOAL5_SIDE_LINE_LOOKAHEAD_IN)),
                                                       -GOAL5_SIDE_LINE_MAX_DEG, GOAL5_SIDE_LINE_MAX_DEG);
            const float off = lemlib::angleError(want, chassis.getPose().theta, false); // + = turn clockwise
            const int turn = static_cast<int>(
                std::clamp(off * GOAL5_SIDE_HELD_KP, -GOAL5_SIDE_HELD_MAX_TURN, GOAL5_SIDE_HELD_MAX_TURN));
            leftMotors.move(STRAIGHT_IN_POWER + turn);
            rightMotors.move(STRAIGHT_IN_POWER - turn);
            pros::delay(10);
        }
        runlog::print("[auton t=%.1fs] back from goal 2's side: at (%.1f, %.1f) heading %.1f before the grab (last grab "
                    "ended at (%.1f, %.1f), the grabs' line y %.1f)\n", runS(), chassis.getPose().x, chassis.getPose().y,
                    chassis.getPose().theta, end.x, end.y, goal5SideLineY);
    } else {
        driveBack(PIN6_STRAIGHT_OFF_GOAL_IN, BACK_TIMEOUT_MS);
        {
            const lemlib::Pose from = chassis.getPose();
            const lemlib::Pose to(from.x + PIN6_BACK_IN, from.y + PIN6_BACK_TOWARD_LINE_IN);
            // doesn't slow below PIN6_DIAG_MIN_SPEED to its end and coasts, rolling straight into the turn to 90
            // (2026-11-30)
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
            chassis.moveToPoint(to.x, to.y, PIN6_BACK_TIMEOUT_MS,
                                {.forwards = false, .minSpeed = PIN6_DIAG_MIN_SPEED, .earlyExitRange = BACK_EXIT_WITHIN_IN});
            bool reset = false;
            while (chassis.isInMotion() && chassis.getPose().distance(to) > BACK_EXIT_WITHIN_IN && !stopAsked()) {
                if (!reset && chassis.getPose().distance(from) >= RESET_AFTER_BACK_IN) {
                    resetWithLiftDown();
                    reset = true;
                }
                pros::delay(10);
            }
            if (!reset && !stopAsked()) resetWithLiftDown();
            chassis.cancelMotion();
            chassis.waitUntilDone();
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        }
        // turn to 90, then a curve (lead PIN6_LEAD) toward the pin, handed over to a straight drive to the pin's own point
        // once within PIN6_STRAIGHT_LAST_IN of it in x
        // counter-clockwise always (2026-11-30): it is about 180, so either way could win by a degree; the turn to goal 2
        // goes clockwise (backOntoGoal5Line, the short way), and the two must go opposite ways so each cycle's turning
        // cancels
        chassis.turnToHeading(PIN3_THETA, PIN6_TURN_TIMEOUT_MS, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE});
        // ends once within FAST_TURN_EXIT_DEG of 90 instead of waiting for LemLib to settle (2026-11-30): the curve and the
        // straight drive held on 90 after it correct the rest
        while (chassis.isInMotion() &&
               std::fabs(lemlib::angleError(PIN3_THETA, chassis.getPose().theta, false)) > FAST_TURN_EXIT_DEG && !stopAsked())
            pros::delay(10);
        chassis.cancelMotion();
        chassis.waitUntilDone();
        const lemlib::Pose pin6 = pastPoint(PIN6_X, PIN6_Y + cycle * PIN68_Y_PER_CYCLE, PIN3_THETA, PIN58_SEARCH_PAST_IN);
        chassis.moveToPose(pin6.x, pin6.y, PIN3_THETA, TO_PIN6_TIMEOUT_MS, {.forwards = true, .lead = PIN6_LEAD});
        while (chassis.isInMotion() && chassis.getPose().x < PIN6_X - PIN6_STRAIGHT_LAST_IN && !stopAsked())
            pros::delay(10);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // run on into the next drive instead of braking hard
        chassis.cancelMotion();
        chassis.waitUntilDone();
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    }
    // then straight on in along the heading the curve left it on, steered by the inertial sensor alone (no odometry
    // point to aim at), L1's grab: claw open, intaking, closing when the sensor sees the pin (2026-11-30). A drive
    // (moveToPoint) to the pin's point, from the odometry, was used before: the curve lined the robot up and that
    // drive then steered it off the line again
    if (STOP_AFTER_PIN5_TURN) {
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        leftMotors.brake();
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] STOP_AFTER_PIN5_TURN: stopped after the drive back, before the grab, at (%.1f, %.1f) "
                    "heading %.1f\n", runS(), chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
        return;
    }
    const bool fromTurn = GOAL5_SIDE_FACE && GOAL5_RETURN_STRAIGHT_TO_PIN;
    const std::uint32_t closedAt = straightInGrab(grabOnly ? "pin 9" : "pin 6-8", PIN3_THETA,
                                                  fromTurn ? GOAL5_RETURN_GRAB_MAX_IN : grabMaxIn, GOAL5_SIDE_FACE,
                                                  grabOnly && PIN9_AS_PIN5, fromTurn ? GOAL5_RETURN_GRAB_MAX_MS : 0,
                                                  fromTurn && GOAL5_RETURN_STEER_Y ? goal5SideLineY : NAN,
                                                  fromTurn ? goal5SideGrabEnd.x : NAN);
    // (anchorOnPin("pin 6-8") was here, 2026-11-29: taken out, goal 2's scores were more consistent without it; back
    // 2026-12-04, see PIN_ANCHOR_ON)
    anchorOnPin(grabOnly ? "pin 9" : "pin 6-8");
    if (grabOnly) return;

    // and score it the way pin 5 was: back off still intaking, face the fifth goal, straight there lifting to the
    // first pin's score height (GOAL2_LIFT_DEG), score
    // as pin 5, and lifting the same way, once it has backed LIFT_AFTER_BACK_IN out of the loader (2026-11-30: it
    // lifted only at the drive in to the goal, its last part since the drive near the goal was added, too late)
    // the intake keeps running CLAW_INTAKE_AFTER_MS (2 s) after the grab, as pins 1-4's (2026-11-30: it stopped as the
    // lift started, 8 in into the back-up)
    // pins 6-8 turn to pin 5's heading too, PIN5_SIDE_THETA (2026-12-04: "using what pin 5 did"; GOAL5_SIDE_THETA before)
    backOntoGoal5Line(false, scoreDeg, backOutIn, false, 0, 127, GOAL2_LIFT_PCT, PIN5_SIDE_THETA);
    goal2Score = true;
    if (GOAL5_STRAIGHT_IN) goal5StraightIn(scoreDeg, GOAL2_LIFT_PCT, closedAt, floorDeg, settleMs);
    else
    liftDrive(scoreDeg, goal5Target().x, goal5Target().y, goal5Target().theta, TO_GOAL5_TIMEOUT_MS, closedAt, 127, GOAL2_LIFT_PCT,
              GOAL5_EXIT_WITHIN_IN, floorDeg, GOAL5_SCORE_EARLY_IN, 0, GOAL5_PUSH_ON_IN,
              GOAL5_LEAD, slowWithinIn, slowSpeed, GOAL5_ALWAYS_PUSH && goal5PushOn); // the score starts on the stall; no stall: on in, at most
                                                     // GOAL5_PUSH_ON_IN
    goal2Score = false;
    finishScore();
    if (liftAfterDeg >= 0) {
        while (macros::isBusy()) pros::delay(10); // the scoring motion, outtake included, is over
        cascade.move_absolute(liftAfterDeg, subsystems::rpm(GOAL2_LIFT_PCT));
    }
}

// set by pin5Test() (Tests tab, "PIN5 TEST"): skills starts at pin 4's goal as above and runs pins 5-8 (it ended
// after pin 5's score until 2026-11-30)
bool pin5OnlyTest = false;

double startLiftReady() {
    if (!START_LIFT_READY) return 0;
    xMotors.brake();
    subsystems::setClaw(false);
    const bool homed = macros::liftHomed();
    const double zeroUp = homed ? 0 : UNHOMED_ZERO_ABOVE_BOTTOM_DEG;
    const double want = START_LIFT_DEG - zeroUp;
    const double was = cascade.get_position();
    const std::uint32_t t0 = pros::millis();
    if (was < want - START_LIFT_NEAR_DEG) {
        cascade.move_absolute(want, subsystems::rpm(100));
        while (cascade.get_position() < want - START_LIFT_NEAR_DEG && pros::millis() - t0 < START_LIFT_MAX_MS &&
               !stopAsked())
            pros::delay(10);
    }
    runlog::print("[auton] start: lift read %.0f, %s; wanted %.0f, at %.0f after %lu ms; claw closed, rollers stopped\n",
                was, homed ? "zeroed on the bottom" : "NEVER ZEROED (started under field control): heights are a guess",
                want, cascade.get_position(), static_cast<unsigned long>(pros::millis() - t0));
    return zeroUp;
}

} // namespace

namespace {

// toggleB one turn, then off the wall with a swing about the left wheels. Returns what to take off the preload's lift
// when the lift was never zeroed (startLiftReady; 0 in every practice run)
double startOfRun() {
    // (2026-12-06) the practice start before anything moves: lift up where B leaves it, claw closed, rollers stopped.
    // liftZeroUp: what to take off the preload's lift when the lift was never zeroed (0 in every practice run)
    const double liftZeroUp = startLiftReady();

    // toggleB one full turn. The colour toggle is paused meanwhile so it doesn't fight it. (Spinning until the
    // optical sensor saw our alliance colour, subsystems::spinToAllianceColour(), was tried and swapped for this;
    // turning it during the first drive instead of before was tried and taken out)
    subsystems::pauseColourToggle(true);
    subsystems::spinTo(toggleB, toggleB.get_position() + START_TOGGLE_DEG, subsystems::rpm(100));
    subsystems::pauseColourToggle(false);

    // (2026-12-06) off the wall with a swing about the left wheels (START_SWING_DEG's note), then into the drive
    // without stopping
    if (START_SWING_DEG > 0 && !stopAsked()) {
        const std::uint32_t swingStart = pros::millis();
        leftMotors.brake(); // HOLD: the side it turns about
        while (chassis.getPose().theta > -START_SWING_DEG && pros::millis() - swingStart < START_SWING_MAX_MS &&
               !stopAsked()) {
            rightMotors.move(START_SWING_POWER);
            pros::delay(10);
        }
        runlog::print("[auton t=%.1fs] swing start: %lu ms, at (%.1f, %.1f) heading %.1f%s\n", runS(),
                    static_cast<unsigned long>(pros::millis() - swingStart), chassis.getPose().x, chassis.getPose().y,
                    chassis.getPose().theta,
                    chassis.getPose().theta > -START_SWING_DEG ? " (TIMED OUT short of it)" : "");
    }
    return liftZeroUp;
}

// the preload: to goal 1 lifting on the way, score, push while it scores, then back off (B's reset on the way)
void scorePreload(double liftZeroUp) {
    // first goal. moveToPose doesn't wait, so the robot is already moving during the lift delay
    chassis.moveToPose(GOAL_X, GOAL_Y, GOAL_THETA, TO_GOAL_TIMEOUT_MS, {.forwards = true});
    pros::delay(PRELOAD_LIFT_DELAY_MS);
    cascade.move_absolute(TO_GOAL_LIFT_DEG - liftZeroUp, subsystems::rpm(LIFT_PERCENT));
    // exactly R1's motion, no outtake after letting go (2026-11-30; the old way, classic, with the 0.3 s outtake waited
    // for, was used from 2026-11-29)
    scoreNoOuttake = true;
    if (PRELOAD_LAND_BELOW_ON) scoreLandBelowDeg = PRELOAD_LAND_BELOW_DEG;
    scoreDownAfterLetGo = true; // (2026-12-05) the lift keeps going down through the 0.3 s after letting go
    scoreStallWithinIn = PRELOAD_STALL_WITHIN_IN; // (2026-12-06) hung on the wall at the start is not the goal
    scoreSquareUp = PRELOAD_SQUARE_UP; // (2026-12-06) straight on the goal before the lift comes down
    waitPoseThenScore(GOAL_X, GOAL_Y, GOAL_THETA, nullptr, POSE_EXIT_WITHIN_IN, PRELOAD_SCORE_EARLY_IN);
    scoreSquareUp = false;
    scoreStallWithinIn = 0;
    scoreLandBelowDeg = macros::NO_LAND_BELOW;
    scoreDownAfterLetGo = false;
    scoreNoOuttake = false;
    // (2026-12-05) the robot keeps driving in, held on GOAL_THETA at PRELOAD_PUSH_POWER, until the scoring motion is
    // completely over (the drive used to end ~1.8 in out and HOLD there while the lift came down)
    {
        const std::uint32_t pushStart = pros::millis();
        while (macros::isBusy() && pros::millis() - pushStart < PRELOAD_PUSH_MAX_MS && !stopAsked()) {
            const float off = lemlib::angleError(GOAL_THETA, chassis.getPose().theta, false); // + = clockwise
            const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
            leftMotors.move(PRELOAD_PUSH_POWER + turn);
            rightMotors.move(PRELOAD_PUSH_POWER - turn);
            pros::delay(10);
        }
        leftMotors.brake();
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] preload: pushed in %lu ms while scoring\n", runS(),
                    static_cast<unsigned long>(pros::millis() - pushStart));
    }
    finishScore(true); // waits the 0.3 s after letting go (no outtake in it) before backing away (2026-11-30)
    // B's reset on the way back, once clear of the goal (RESET_AFTER_BACK_IN), before the first pin's grab. It
    // carries on during the grab (it doesn't use the claw); the lift to the second goal waits for it (liftDrive)
    driveBack(BACK_IN, BACK_TIMEOUT_MS, [] { resetToAutonLoad(PIN12_LOAD_DEG); }, RESET_AFTER_BACK_IN);
}

// pin 1: L1's grab, turn, score on goal 1 from the side (facing 90, level 1), back off (B's reset on the way)
void pin1() {
    // first pin
    const std::uint32_t closedAt = grabPin(PIN_X, PIN_Y, PIN_THETA, POSE_EXIT_WITHIN_IN, PIN12_CATCH_AFTER_MS, true,
                                           TO_PIN_TIMEOUT_MS, PIN1_CATCH_WITHIN_IN);

    // turn on the spot to face the goal first, so the drive there is a straight line: from facing -45 the one
    // curved drive to facing 90 ran out of time about 9 in short, twice (2026-11-28/29), as at the third goal
    turnToPointFast(GOAL2_X, GOAL2_Y, RETURN_TURN_TIMEOUT_MS); // ends within 3 deg, not settled (2026-11-30)
    // second goal: GOAL2_LIFT_DEG (500 deg; was level 1 alliance height, 440)
    scoreSoft = true; // the pin often bounced out of the cup here (2026-11-30; R1's motion with no outtake was tried
    // the same day by mistake, meant for the preload)
    scoreSquareUp = PIN1_SQUARE_UP;
    scoreLandBelowDeg = PIN1_LAND_BELOW_ON ? PIN1_LAND_BELOW_DEG : macros::NO_LAND_BELOW;
    liftDrive(GOAL2_LIFT_DEG, GOAL2_X, GOAL2_Y, GOAL2_THETA, TO_GOAL2_TIMEOUT_MS, closedAt);
    scoreLandBelowDeg = macros::NO_LAND_BELOW;
    scoreSquareUp = false;
    scoreSoft = false;
    finishScore();
    // B's reset on the way back, once clear of the goal, as after the first goal: the lift stayed up at the goal's
    // height through the second pin's grab (2026-11-29). The lift to the third goal waits for it (liftDrive)
    while (macros::isBusy()) pros::delay(10); // the score's outtake is over first: B would cancel it
    driveBack(BACK_IN, BACK_TIMEOUT_MS, [] { resetToAutonLoad(PIN2_LOAD_DEG); }, RESET_AFTER_BACK_IN);
}

// pin 2: L1's grab, turn, score on goal 1 from the front (facing 180, level 2)
void pin2() {
    // second pin
    const std::uint32_t closed2At = grabPin(PIN2_X, PIN2_Y, PIN2_THETA, POSE_EXIT_WITHIN_IN, PIN12_CATCH_AFTER_MS, true,
                                            TO_PIN_TIMEOUT_MS, PIN12_CATCH_WITHIN_IN);

    // turn on the spot to face the goal first, so the drive there is a straight line: the one curved drive from
    // facing 47.5 to facing 180 was too tight a turn and ended in the wrong place (2026-11-25)
    turnToPointFast(GOAL3_X, GOAL3_Y, RETURN_TURN_TIMEOUT_MS); // ends within 3 deg, not settled (2026-11-30)

    // third goal: GOAL3_LIFT_DEG (700 deg; was level 2 alliance height, 640)
    // (driving to the point and on into the goal until the drivetrain stalled, then scoring, was tried 2026-11-29
    // and taken out: it ended far to the left)
    // all the way to the point before scoring (2026-11-30)
    liftDrive(GOAL3_LIFT_DEG, GOAL3_X, GOAL3_Y, GOAL3_THETA, TO_GOAL3_TIMEOUT_MS, closed2At, 127, LIFT_PERCENT,
              ALL_THE_WAY_EXIT_IN, macros::NO_PLACE_FLOOR, ALL_THE_WAY_EARLY_IN);
    finishScore();
}

// pins 3 and 4 from the match loader, each scored on goal 1 from the front (levels 3 and 4): thirdPinCycle
void pins3And4() {
    // third pin, scored at the third goal's point at level 3 alliance height (900 deg)
    // (2026-11-30: at pin 4's point, y 22, all the way there, the score starting when it gets there or stalls on the
    // way; it was at the third goal's point, starting SCORE_EARLY_IN out)
    // (slower for the last PIN4_SLOW_WITHIN_IN, as pin 4, 2026-11-30)
    thirdPinCycle(AUTON_LEVEL3_DEG, STACK_PLACE_FLOOR_DEG, PIN3_X, PIN3_Y, GOAL4_X, GOAL4_Y, 127, true,
                  0, 0, 0, PIN4_SLOW_WITHIN_IN, PIN4_SLOW_SPEED);

    // the same again, at level 4 alliance height (1020 deg)
    // (all the way to the point before scoring, 2026-11-30)
    thirdPinCycle(subsystems::CASCADE_ALLIANCE[3] + subsystems::DRIVER_ALLIANCE_EXTRA_DEG + PIN4_LIFT_EXTRA_DEG, STACK_PLACE_FLOOR_HIGH_DEG, PIN4_X, PIN4_Y,
                  GOAL4_X, GOAL4_Y,
                  LEVEL4_MAX_SPEED, true, PIN4_SCORE_EARLY_IN, PIN4_STALL_WAIT_MS, PIN4_PUSH_ON_IN,
                  PIN4_SLOW_WITHIN_IN, PIN4_SLOW_SPEED, true); // the gentler line-up (PIN4_LINEUP_*)
}

// pin 5: back toward the loader, turn to 90, creep in and grab. Returns millis() when the claw closed
std::uint32_t grabPin5() {
    std::uint32_t closed5At = pros::millis();
    // after the fourth pin's score: wait for the scoring motion to end completely (its outtake too) before backing
    // away: leaving straight away sometimes knocked the stack over (2026-11-27; a further 0.3 s wait was tried)
    while (macros::isBusy()) pros::delay(10);
    // (2026-12-04) and a further PIN4_AFTER_SCORE_MS still before backing away, so the stack settles
    pros::delay(PIN4_AFTER_SCORE_MS);

    // back up + B and turn to 90 again, then the fifth pin the same way as pins 3 and 4: dead straight ahead along 90
    // (straightAheadTo), aimed PIN_SEARCH_PAST_IN past the point (2026-11-30). (Turned with the team's turn to face
    // the pin's point itself before that, 2026-11-29: that small turn ended still spinning and was the least exact;
    // straight along 90 had caught it 1.8 in to the left back when pin 5's point was 1 in right of pin 4's)
    {
        const lemlib::Pose before5 = chassis.getPose();
        const lemlib::Pose back5To(back3Target.x, back3Target.y - (BACK3_IN - PIN5_BACK3_IN));
        const float back5In = before5.distance(back5To);
        const bool toPoint = PIN5_BACK_TO_PIN4S_POINT && back3TargetSet && back5In >= PIN5_BACK_POINT_MIN_IN &&
                             back5In <= PIN5_BACK_POINT_MAX_IN;
        backUpAndTurn(PIN5_BACK3_IN, RESET_AFTER_BACK3_IN, false, toPoint ? &back5To : nullptr);
        runlog::print("[auton t=%.1fs] pin 5: backed from (%.1f, %.1f) heading %.1f %s (%.1f, %.1f), %.1f in away; at "
                    "(%.1f, %.1f) heading %.1f after the turn\n", runS(), before5.x, before5.y,
                    std::remainder(before5.theta, 360.0f),
                    toPoint ? "to the point pin 4's back-up aimed at" : "straight back; pin 4's point was",
                    back5To.x, back5To.y, back5In, chassis.getPose().x, chassis.getPose().y,
                    std::remainder(chassis.getPose().theta, 360.0f));
    }
    exactTurn("pin 5", PIN3_THETA); // then onto 90 exactly (2026-11-30)
    // (2026-12-06) the turn to 90 can jam: pin 4's score had left the robot twisted 17 deg, so the back-up above
    // (straight back the way it faces) carried it about 7 in toward the loader's wall, and the turn stopped at 116
    // with the exact turn's 0.6 s at power 45 moving it 0.25 deg. Pin 5 was then grabbed at 120, the back-up to goal
    // 2's side went 5 in past its spot, goal 2 was hit 37 deg off and pin 6 was missed ("we drive back too far into
    // wall, and we fail to get the pin properly"). If the heading is still more than PIN5_TURN_JAM_DEG off: straight
    // back PIN5_UNJAM_BACK_IN (away from the wall it faces) and the turn again. A turn that ends as usual (91.0 to
    // 91.4 logged) never comes here, so a good run is no slower
    if (std::fabs(lemlib::angleError(PIN3_THETA, chassis.getPose().theta, false)) > PIN5_TURN_JAM_DEG && !stopAsked()) {
        const lemlib::Pose jam = chassis.getPose();
        driveBack(PIN5_UNJAM_BACK_IN, PIN5_UNJAM_BACK_TIMEOUT_MS);
        chassis.turnToHeading(PIN3_TURN_THETA, PIN3_TURN_TIMEOUT_MS);
        chassis.waitUntilDone();
        exactTurn("pin 5, after backing off", PIN3_THETA);
        runlog::print("[auton t=%.1fs] pin 5: the turn to 90 had stopped at %.1f at (%.1f, %.1f): backed off %.1f in and "
                    "turned again, now %.1f at (%.1f, %.1f)\n", runS(), jam.theta, jam.x, jam.y, PIN5_UNJAM_BACK_IN,
                    chassis.getPose().theta, chassis.getPose().x, chassis.getPose().y);
    }
    // L2's grab (claw closed, intaking all the way: grabPinL2) for this pin (2026-11-29; L1's was used before)
    // dead straight along 90 from where the back-up left it, as pins 3 and 4. (Steering onto the pin's line, y PIN5_Y,
    // ending facing 90, was tried 2026-11-30 and taken out; the back-up is shorter instead, PIN5_BACK3_IN)
    // L2's grab (claw closed, intaking), driving in until the claw touches the loader and backing off from it
    // (PIN5_CREEP_*), then a PIN5_GOT_WAIT_MS wait, still intaking, before backing up (2026-11-30; L1's grab was tried
    // the same day and taken out)
    const lemlib::Pose from5 = chassis.getPose();
    while (macros::isRunning(macros::Macro::PlaceRelease)) pros::delay(10); // its outtake would stop the intake
    // it rode on the bottom up to here (LIFT_DOWN_WHILE_DRIVING, 2026-12-02); pin 5 now grabs with it still fully
    // down (PIN5_LIFT_FULLY_DOWN), not at B's loading height
    // (2026-12-05) a little up off the bottom (PIN5_LIFT_OFF_FLOOR_DEG): fully down, the claw dragged on the floor and
    // the drive in barely moved
    liftToLoad(PIN5_LIFT_FULLY_DOWN ? subsystems::CASCADE_MIN + PIN5_LIFT_OFF_FLOOR_DEG : AUTON_LOAD_DEG);
    subsystems::setClaw(PIN5_L1_GRAB); // L1: open; L2: closed
    const std::uint32_t claw5OpenedAt = pros::millis();
    bool gotPin = false;
    // L1's catch: the sensor sees the pin in the open claw (not in the first CLAW_IGNORE_MS, as the driver's L1)
    auto l1Sees = [&] {
        if (!PIN5_L1_GRAB || pros::millis() - claw5OpenedAt < subsystems::CLAW_IGNORE_MS) return false;
        const std::int32_t mm = clawSensor.get_distance();
        return mm > 0 && mm <= subsystems::CLAW_CATCH_MM;
    };
    // the moment it sees the pin: stop dead (HOLD; the drive in coasts) and close the claw (2026-12-04)
    float seenX = NAN;
    auto stopOnPin = [&] {
        seenX = chassis.getPose().x;
        lastCatch = {true, chassis.getPose(), static_cast<int>(clawSensor.get_distance())};
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        leftMotors.brake();
        rightMotors.brake();
        if (PIN5_L1_GRAB) grabClose();
    };
    xMotors.move_velocity(subsystems::rpm(100));
    lastCatch.valid = false;
    // full speed to PIN5_CREEP_FROM_X, ending still moving at the creep power (no slowing down, no stop)
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // the ~10 ms between this drive's end and the creep: coast
    chassis.moveToPoint(PIN5_CREEP_FROM_X, from5.y, TO_PIN_TIMEOUT_MS,
                        {.forwards = true, .maxSpeed = PIN5_IN_MAX_SPEED,
                         .minSpeed = static_cast<float>(PIN5_CREEP_POWER), .earlyExitRange = 1});
    while (chassis.isInMotion()) {
        if (l1Sees()) {
            gotPin = true;
            chassis.cancelMotion();
            stopOnPin();
            break;
        }
        pros::delay(10);
    }
    chassis.waitUntilDone();
    // then straight on at the creep power until it touches the loader
    const lemlib::Pose creepFrom = chassis.getPose();
    if (!gotPin) {
        leftMotors.move(PIN5_CREEP_POWER);
        rightMotors.move(PIN5_CREEP_POWER);
    }
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    const std::uint32_t creepStart = pros::millis();
    int slowMs = 0;
    bool touched = false;
    while (!gotPin && !stopAsked() && pros::millis() - creepStart < PIN5_CREEP_MAX_MS &&
           chassis.getPose().distance(creepFrom) < PIN5_CREEP_MAX_IN) {
        // the pin is in the claw: stop here, no pushing on into the loader (2026-12-03)
        const std::int32_t mm = clawSensor.get_distance();
        if (l1Sees() || (!PIN5_L1_GRAB && PIN5_STOP_ON_PIN && mm > 0 && mm <= L2_GOT_PIN_MM)) {
            gotPin = true;
            stopOnPin();
            break;
        }
        const bool slow = std::fabs(leftMotors.get_actual_velocity()) < PIN5_TOUCH_RPM &&
                          std::fabs(rightMotors.get_actual_velocity()) < PIN5_TOUCH_RPM;
        slowMs = slow ? slowMs + 10 : 0;
        if (slowMs >= PIN5_TOUCH_MS) {
            touched = true;
            break;
        }
        pros::delay(10);
    }
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    if (PIN5_L1_GRAB) grabClose(); // caught, or touched / gave up: close there
    const float touchX = chassis.getPose().x;
    // back off from the loader to the spot to intake from
    if (touched && !stopAsked()) driveBack(PIN5_BACK_OFF_IN, PIN5_BACK_OFF_TIMEOUT_MS, nullptr, 0, 0.2);
    closed5At = pros::millis();
    runlog::print("[auton t=%.1fs] pin 5: from x %.1f, creeping from x %.1f, %s at x %.1f, backed off to x %.1f, sensor "
                "%d mm (saw it at x %.1f)\n", runS(), from5.x, creepFrom.x,
                gotPin ? "saw the pin in the claw" : touched ? "touched the loader" : "never touched (gave up)",
                touchX, chassis.getPose().x, static_cast<int>(clawSensor.get_distance()), seenX);
    // (2026-11-30: a slow creep on in until the drive stalled, then 0.2 s more, was tried and taken out: pin 5 sits in
    // the match loader, and the stall was the claw pushing the loader, not the pin going in. The drive stops when the
    // sensor sees the pin in the claw, L2_GOT_PIN_MM; the stall check in it only stops it pushing if it is blocked)
    pros::delay(PIN5_GOT_WAIT_MS);
    // the intake keeps going CLAW_INTAKE_AFTER_MS (2 s) after the grab, as the other grabs', liftDrive stopping it
    // (2026-11-30: stopping it 0.5 s after the grab, then at the end of the back-up, were tried the same day)
    // corrected too (2026-11-29). L2's grab now only counts the pin at L2_GOT_PIN_MM, in the claw, so the sensor's
    // reading is a real distance. (At CLAW_CATCH_MM, 100, the closed claw itself read as a pin and the correction
    // moved x +7.7 in wrongly)
    anchorOnPin("pin 5");
    return closed5At;
}

// STOP_AFTER_PIN5_GRAB (a test switch, false in a real run): instead of pin 5's score, one way toward goal 2 tried
void pin5TryTowardGoal2() {
        // the new way to goal 2 being tried (2026-11-30): straight back PIN5_TRY_BACK_IN, turn to PIN5_TRY_THETA, then
        // a move to (PIN5_TRY_X, PIN5_TRY_Y) ending facing PIN5_TRY_THETA, lifting to 400 on the way. No score
        // the lift goes up to GOAL5_LIFT_DEG (400) once it has backed LIFT_AFTER_BACK_IN (8 in) out of the loader, and
        // the intake stops then, as before (2026-11-30)
        driveBack(PIN5_TRY_BACK_IN, PIN5_TRY_BACK_TIMEOUT_MS, [] {
            while (macros::isRunning(macros::Macro::ResetAll)) pros::delay(10);
            cascade.move_absolute(GOAL5_LIFT_DEG, subsystems::rpm(LIFT_PERCENT));
            xMotors.brake();
        }, LIFT_AFTER_BACK_IN);
        const lemlib::Pose afterBack = chassis.getPose();
        chassis.turnToHeading(PIN5_TRY_THETA, PIN5_GOAL_TURN_TIMEOUT_MS);
        chassis.waitUntilDone();
        const lemlib::Pose afterTurn = chassis.getPose();
        chassis.moveToPose(PIN5_TRY_X, PIN5_TRY_Y, PIN5_TRY_THETA, PIN5_TRY_TIMEOUT_MS, {.forwards = true});
        chassis.waitUntilDone();
        const lemlib::Pose end = chassis.getPose();
        runlog::print("[auton t=%.1fs] pin 5 try: after backing (%.1f, %.1f) heading %.1f; after the turn heading %.1f; "
                    "ended at (%.1f, %.1f) heading %.1f (aimed at (%.1f, %.1f) heading %.1f)\n", runS(), afterBack.x,
                    afterBack.y, std::remainder(afterBack.theta, 360.0f), std::remainder(afterTurn.theta, 360.0f), end.x,
                    end.y, std::remainder(end.theta, 360.0f), PIN5_TRY_X, PIN5_TRY_Y, PIN5_TRY_THETA);
}

// pin 5's score: back out of the loader, turn to goal 2's side face, straight in, score
void scorePin5(std::uint32_t closed5At) {
    // back off still intaking, then to the fifth goal lifting to 300 on the way, and score there. The claw stays
    // closed from the grab until the scoring motion opens it
    // back off onto the goal's line and turn to face it (backOntoGoal5Line), so the drive there is a straight line;
    // the intake runs on the normal CLAW_INTAKE_AFTER_MS after the grab (liftDrive stops it)
    backOntoGoal5Line(false, GOAL5_LIFT_DEG, GOAL5_STRAIGHT_BACK_SHORT_IN, true, PIN5_BACK_START_IN,
                      PIN5_BACK_START_SPEED, GOAL2_LIFT_PCT, PIN5_SIDE_THETA); // lifting on the back-up (2026-11-30); slower at first (2026-12-04)
    // (no outtake after letting go, only the 0.3 s wait, was tried 2026-11-30 and taken out: it outtakes again)
    // exactly R1's motion but no outtake after letting go (scoreNoOuttake, 2026-11-30), lifted to 400, starting only
    // once the robot is all the way at the goal's point
    // (or stalls against it): starting SCORE_EARLY_IN (4 in) out, the claw opening cut the drive off about 3.7 in short.
    // (The preload's old way, classic, with the 0.3 s outtake waited for, was used from 2026-11-29 to 2026-11-30)
    scoreNoOuttake = true;
    // (2026-12-03) the claw only opens once the lift is down to PIN5_LAND_BELOW_DEG: it let go at 91 with the pin on
    // the empty goal's rim (the lift slowed there and that counted as landed)
    scoreLandBelowDeg = PIN5_LAND_BELOW_DEG;
    goal2Score = true;
    // (2026-12-04) pin 5 settles PIN5_SETTLE_MS against the goal, pushing gently, before the score starts
    // (2026-12-05) as the preload: the lift keeps going down through the 0.3 s after letting go, and the robot keeps
    // pushing in (GOAL5_IN_PUSH_POWER, held on the side heading) until the scoring motion is completely over
    scoreDownAfterLetGo = PIN5_DOWN_AFTER_LET_GO; // off (2026-12-06), was on 2026-12-05
    if (GOAL5_STRAIGHT_IN) {
        goal5StraightIn(GOAL5_LIFT_DEG, GOAL2_LIFT_PCT, closed5At, macros::NO_PLACE_FLOOR, PIN5_SETTLE_MS);
        const std::uint32_t pushStart = pros::millis();
        while (macros::isBusy() && pros::millis() - pushStart < PRELOAD_PUSH_MAX_MS && !stopAsked()) {
            const float off = lemlib::angleError(goal5SideThetaNow, chassis.getPose().theta, false); // + = clockwise
            const int turn = static_cast<int>(std::clamp(off * GOAL5_IN_KP, -30.0f, 30.0f));
            leftMotors.move(GOAL5_IN_PUSH_POWER + turn);
            rightMotors.move(GOAL5_IN_PUSH_POWER - turn);
            pros::delay(10);
        }
        leftMotors.brake();
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] pin 5: pushed in %lu ms more while the score finished\n", runS(),
                    static_cast<unsigned long>(pros::millis() - pushStart));
    }
    else
    liftDrive(GOAL5_LIFT_DEG, goal5Target().x, goal5Target().y, goal5Target().theta, TO_GOAL5_TIMEOUT_MS, closed5At, 127, GOAL2_LIFT_PCT,
              GOAL5_EXIT_WITHIN_IN, macros::NO_PLACE_FLOOR, PIN5_SCORE_EARLY_IN, 0, GOAL5_PUSH_ON_IN,
              GOAL5_LEAD, 0, 127, GOAL5_ALWAYS_PUSH);
    goal2Score = false;
    scoreDownAfterLetGo = false;
    scoreLandBelowDeg = macros::NO_LAND_BELOW;
    scoreNoOuttake = false;
    finishScore(true); // waits the 0.3 s after letting go (no outtake in it) before backing away (2026-11-30)
}

// pins 6, 7 and 8: each from goal 2 back to the loader, grab, and back to goal 2 to score on the stack
// (wallPinCycle). false = STOP_AFTER_PIN5_TURN stopped the run before pin 6's grab
bool pins6To8() {
    // sixth pin, then a seventh and an eighth the same way (2026-11-27): each from the fifth goal back to the
    // third-pin spot, grab, and back to the fifth goal to score (wallPinCycle)
    // all three go onto the fifth goal, on top of pin 5 and each other, so each lifts higher (at 500 each, pin 7
    // landed at 143 on top of the stack, 2026-11-27)
    // PIN5 TEST with PIN5_TEST_LOW_LIFT: pins 6-8 all score at pin 6's height, and nothing lifts after a score
    const bool lowLift = pin5OnlyTest && PIN5_TEST_LOW_LIFT;
    goal5PushOn = !GOAL5_SIDE_FACE; // pins 6 and 7 score on the first stall (goal5PushOn's note)
    scoreSoft = true; // the pin often bounced out of the cup here (2026-11-30)
    wallPinCycle(GOAL2_LIFT_DEG, lowLift ? -1 : PIN6_LIFT_AFTER_DEG); // the sixth, 500; the lift goes back up to 300 after its score
    scoreSoft = false;
    if (STOP_AFTER_PIN5_TURN) return false; // (it stopped before pin 6's grab)
    // the seventh, level 2 (700), letting go at STACK_PLACE_FLOOR_DEG at the lowest; the eighth, level 3 (900), at
    // STACK_PLACE_FLOOR_HIGH_DEG at the lowest
    if (lowLift) wallPinCycle(GOAL2_LIFT_DEG);
    else wallPinCycle(AUTON_LEVEL2_DEG, -1, STACK_PLACE_FLOOR_DEG);
    goal5PushOn = true;
    // (pin 8 slower for the last PIN4_SLOW_WITHIN_IN, as pin 4, 2026-11-30, taken out 2026-12-01: the drive in now as
    // pins 5-7's. The slow zone's wait doesn't watch for a stall, and with the pose drifted pin 8 reached the goal
    // while the odometry still read 16.7 in out: it pushed against the goal for the drive's whole 2.5 s, two runs)
    // (2026-12-04) pin 8 settles PIN8_SETTLE_MS against the goal (pushing gently) before the score starts: wobbly
    if (lowLift) wallPinCycle(GOAL2_LIFT_DEG, -1, macros::NO_PLACE_FLOOR, false, 0, 0, 127, GOAL5_STRAIGHT_BACK_IN,
                              STRAIGHT_IN_MAX_IN, PIN8_SETTLE_MS);
    else wallPinCycle(AUTON_LEVEL3_DEG, -1, STACK_PLACE_FLOOR_HIGH_DEG, false, 0, 0, 127,
                 GOAL5_STRAIGHT_BACK_IN, STRAIGHT_IN_MAX_IN, PIN8_SETTLE_MS); // pin 8, deepest in the loader: backs out the full 15 in
    return true;
}

// pin 9: the same way back to the loader and the same grab, kept in the claw; then a sidestep toward the wall,
// straight back along it and a turn to face 0
void pin9() {
    // a ninth pin, grabbed and held, not scored (2026-11-30): the same way back to the loader and the same grab. It is
    // the deepest yet, so its straight drive in may go PIN9_GRAB_MAX_IN
    wallPinCycle(0, -1, macros::NO_PLACE_FLOOR, true, 0, 0, 127, GOAL5_STRAIGHT_BACK_IN, PIN9_GRAB_MAX_IN);
    // then (2026-11-30) a short curve over toward the wall, straight back PIN9_BACK_IN held on goal 1's heading, then
    // a turn to face 0
    {
        // first a little over toward the wall (the robot's left: +y facing 90), backing out of the loader along a gentle
        // curve that ends facing goal 1's heading (GOAL2_THETA, 90) (2026-11-30)
        const lemlib::Pose atPin = chassis.getPose();
        chassis.moveToPose(atPin.x - PIN9_SIDESTEP_BACK_IN, atPin.y + PIN9_SIDESTEP_LEFT_IN, GOAL2_THETA,
                           PIN9_SIDESTEP_TIMEOUT_MS, {.forwards = false});
        const lemlib::Pose sidestep(atPin.x - PIN9_SIDESTEP_BACK_IN, atPin.y + PIN9_SIDESTEP_LEFT_IN);
        while (chassis.isInMotion() && chassis.getPose().distance(sidestep) > PIN9_SIDESTEP_EXIT_IN && !stopAsked())
            pros::delay(10);
        chassis.cancelMotion();
        chassis.waitUntilDone();
        // then straight back PIN9_BACK_IN held on goal 1's heading by the inertial sensor (no odometry point to
        // steer at): fast, PIN9_BACK_POWER, then PIN9_BACK_SLOW_POWER for the last PIN9_BACK_SLOW_IN, and stop
        const lemlib::Pose from = chassis.getPose();
        const std::uint32_t start = pros::millis();
        while (!stopAsked() && pros::millis() - start < PIN9_BACK_TIMEOUT_MS) {
            // how far is left before the motors let go: to x PIN9_BACK_TO_X less the roll (PIN9_BACK_TO_FIXED_X,
            // 2026-12-07), or PIN9_BACK_IN from where the sidestep left it (before)
            const float left = PIN9_BACK_TO_FIXED_X
                                   ? chassis.getPose().x - (PIN9_BACK_TO_X + PIN9_BACK_ROLL_IN)
                                   : PIN9_BACK_IN - chassis.getPose().distance(from);
            if (left <= 0) break;
            const float off = lemlib::angleError(GOAL2_THETA, chassis.getPose().theta, false); // + = turn clockwise
            const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
            const int power = left <= PIN9_BACK_SLOW_IN ? PIN9_BACK_SLOW_POWER : PIN9_BACK_POWER;
            leftMotors.move(-power + turn);
            rightMotors.move(-power - turn);
            pros::delay(10);
        }
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        // ends once within FAST_TURN_EXIT_DEG of PIN9_END_THETA instead of waiting for LemLib to settle (2026-11-30)
        chassis.turnToHeading(PIN9_END_THETA, PIN9_TURN_TIMEOUT_MS);
        while (chassis.isInMotion() &&
               std::fabs(lemlib::angleError(PIN9_END_THETA, chassis.getPose().theta, false)) > FAST_TURN_EXIT_DEG &&
               !stopAsked())
            pros::delay(10);
        chassis.cancelMotion();
        chassis.waitUntilDone();
        runlog::print("[auton t=%.1fs] pin 9: backed %.1f in to (%.1f, %.1f), heading %.1f\n", runS(),
                    chassis.getPose().distance(from), chassis.getPose().x, chassis.getPose().y,
                    std::remainder(chassis.getPose().theta, 360.0f));
    }
}

// the end: a wiggle, then back, turn to 180 and straight in to the last goal to score pin 9
void theEnd() {
    // the end (2026-12-03): the same wiggle farSide does at its start, forward, back, forward
    // (2026-12-06, "add a back before this") back END_WIGGLE_FIRST_BACK_MS first: back, forward, back, forward.
    // 0 = no back first, as before
    {
        const int powers[] = {-WIGGLE_POWER, WIGGLE_POWER, -WIGGLE_POWER, WIGGLE_POWER};
        const int times[] = {END_WIGGLE_FIRST_BACK_MS, END_WIGGLE_FIRST_FORWARD_MS, END_WIGGLE_SECOND_BACK_MS,
                             END_WIGGLE_LAST_FORWARD_MS};
        // (2026-12-07) each part's real time and how far it moved (+ forward, - back, along the heading at the
        // start), and how fast the drive was already going when the wiggle began
        const char* names[] = {"back", "forward", "back", "forward"};
        const float startRpm = (leftMotors.get_actual_velocity() + rightMotors.get_actual_velocity()) / 2;
        const float rad = lemlib::degToRad(chassis.getPose().theta);
        float moved[4] = {};
        std::uint32_t took[4] = {};
        for (int i = 0; i < 4 && !stopAsked(); ++i) {
            if (times[i] <= 0) continue;
            const lemlib::Pose p0 = chassis.getPose();
            const std::uint32_t t0 = pros::millis();
            leftMotors.move(powers[i]);
            rightMotors.move(powers[i]);
            pros::delay(times[i]);
            const lemlib::Pose p1 = chassis.getPose();
            took[i] = pros::millis() - t0;
            moved[i] = (p1.x - p0.x) * std::sin(rad) + (p1.y - p0.y) * std::cos(rad);
        }
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] wiggle done: moving at %.0f rpm when it began; %s %lu ms %+.2f in, %s %lu ms "
                      "%+.2f in, %s %lu ms %+.2f in, %s %lu ms %+.2f in\n", runS(), startRpm,
                      names[0], static_cast<unsigned long>(took[0]), moved[0], names[1],
                      static_cast<unsigned long>(took[1]), moved[1], names[2], static_cast<unsigned long>(took[2]),
                      moved[2], names[3], static_cast<unsigned long>(took[3]), moved[3]);
    }

    // (2026-12-04) then score pin 9: straight back END_BACK_IN held on heading END_BACK_THETA, turn to END_THETA, and
    // to (END_X, END_Y, END_THETA) lifting to level 1 alliance height on the way, the scoring motion once there
    if (END_SCORE && !stopAsked()) {
        const lemlib::Pose from = chassis.getPose();
        const std::uint32_t start = pros::millis();
        while (!stopAsked() && pros::millis() - start < END_BACK_TIMEOUT_MS &&
               chassis.getPose().distance(from) < END_BACK_IN) {
            const float off = lemlib::angleError(END_BACK_THETA, chassis.getPose().theta, false); // + = turn clockwise
            const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
            leftMotors.move(-END_BACK_POWER + turn);
            rightMotors.move(-END_BACK_POWER - turn);
            pros::delay(10);
        }
        // (2026-12-04) chained: coasts into the turn and from the turn into the drive, no hard stops between
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
        runlog::print("[auton t=%.1fs] end: backed %.1f in to (%.1f, %.1f), heading %.1f\n", runS(),
                    chassis.getPose().distance(from), chassis.getPose().x, chassis.getPose().y,
                    std::remainder(chassis.getPose().theta, 360.0f));
        if (!stopAsked()) {
            const std::uint32_t turnStart = pros::millis();
            const float turnFrom = chassis.getPose().theta;
            if (END_TURN_MIN_SPEED > 0) // (2026-12-07) at END_TURN_MIN_SPEED at least, ending within END_TURN_EXIT_DEG
                chassis.turnToHeading(END_THETA, END_TURN_TIMEOUT_MS,
                                      {.minSpeed = END_TURN_MIN_SPEED,
                                       .earlyExitRange = END_TURN_EXIT_DEG});
            else chassis.turnToHeading(END_THETA, END_TURN_TIMEOUT_MS);
            while (chassis.isInMotion() &&
                   std::fabs(lemlib::angleError(END_THETA, chassis.getPose().theta, false)) >
                       (END_TURN_MIN_SPEED > 0 ? END_TURN_EXIT_DEG : FAST_TURN_EXIT_DEG) &&
                   !stopAsked())
                pros::delay(10);
            chassis.cancelMotion();
            chassis.waitUntilDone();
            runlog::print("[auton t=%.1fs] end: turned to %.0f, heading %.1f -> %.1f after %lu ms\n", runS(), END_THETA,
                          turnFrom, chassis.getPose().theta, static_cast<unsigned long>(pros::millis() - turnStart));
        }
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        if (!END_DRIVE_AND_SCORE) {
            const lemlib::Pose finalFrom = chassis.getPose();
            const std::uint32_t finalStart = pros::millis();
            while (END_FINAL_IN > 0 && !stopAsked() && pros::millis() - finalStart < END_FINAL_TIMEOUT_MS) {
                const float gone = chassis.getPose().distance(finalFrom);
                if (gone >= END_FINAL_IN) break;
                const float off = lemlib::angleError(END_THETA, chassis.getPose().theta, false); // + = clockwise
                const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
                const int power = gone >= END_FINAL_IN - END_FINAL_SLOW_IN ? END_FINAL_SLOW_POWER : END_FINAL_POWER;
                leftMotors.move(power + turn);
                rightMotors.move(power - turn);
                pros::delay(10);
            }
            leftMotors.brake();
            rightMotors.brake();
            if (END_FINAL_IN > 0)
                runlog::print("[auton t=%.1fs] end: drove %.1f of %.1f in on %.1f\n", runS(),
                            chassis.getPose().distance(finalFrom), END_FINAL_IN, END_THETA);
            runlog::print("[auton t=%.1fs] end: turned to %.1f at (%.1f, %.1f), done (END_DRIVE_AND_SCORE off)\n", runS(),
                        std::remainder(chassis.getPose().theta, 360.0f), chassis.getPose().x, chassis.getPose().y);
        }
        if (END_DRIVE_AND_SCORE && !stopAsked()) {
            // closedAt 0: motors 14/16 stop at once (pin 9's grab was long ago); the score starts when the drive ends
            // or the robot stalls (earlyIn 0)
            if (END_STRAIGHT_IN)
                straightInScore("end", END_THETA, END_IN_MAX_IN, END_IN_POWER, END_IN_END_POWER, END_IN_EASE_IN,
                                END_IN_RAMP_PER_TICK, END_IN_TIMEOUT_MS, AUTON_LEVEL1_DEG, LIFT_PERCENT, 0,
                                macros::NO_PLACE_FLOOR);
            else
            liftDrive(AUTON_LEVEL1_DEG, END_X, END_Y, END_THETA, END_DRIVE_TIMEOUT_MS, 0, 127, LIFT_PERCENT,
                      POSE_EXIT_WITHIN_IN, macros::NO_PLACE_FLOOR, 0, 0, 0, 0.6, 0, 127, false, END_DRIVE_MIN_SPEED);
            finishScore();
            runlog::print("[auton t=%.1fs] end: scored at (%.1f, %.1f), heading %.1f\n", runS(), chassis.getPose().x,
                        chassis.getPose().y, std::remainder(chassis.getPose().theta, 360.0f));
        }
    }
}

} // namespace

// Qual routine 2
void skills() {
    runStartMs = pros::millis();
    // pin 5's line and x are set again by this run's pin 5 grab (they kept the last run's before, 2026-12-04)
    goal5SideLineY = NAN;
    goal5SideLineX = NAN;
    fastBackups = true; // (driveBack: its long back-ups keep their speed to the end, 2026-11-30)
    // (2026-12-06) the claw's rollers stop on time after a grab (rollersWatch), in this routine only: off again
    // however the routine ends (it has early returns)
    struct RollersWatchScope {
        RollersWatchScope() {
            rollersWatchOn = true;
            rollersHeldSince = 0;
        }
        ~RollersWatchScope() { rollersWatchOn = false; }
    } rollersWatchScope;
    // The inertial sensor's heading creep, measured while the robot last stood still (imuwatch.cpp). A good sensor
    // reads under 0.02 deg/s. Every 0.1 deg/s is 4 deg of heading by 40 s into the run, about 3 in off over a 40 in
    // drive: the first thing to rule out when the pose drifts late in a run (2026-12-01)
    runlog::print("[auton] heading creep standing still before this run: %+.3f deg/s (good: under 0.02)\n",
                imuwatch::driftDps());
    pinAnchorX = pinAnchorY = pinAnchorTheta = NAN; // set again by this run's first pin-3 catch (anchorOnPin)
    back3TargetSet = false; // set again by this run's pin 3/4 back-ups
    goal5SideLineY = NAN; // set again by pin 5's grab
    chassis.setPose(0, 0, 0);
    pros::delay(20); // twice, as farSide: the odometry task can write over a setPose that lands in the middle of its
    chassis.setPose(0, 0, 0); // update (2026-12-06; once until then)
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD); // driver control sets it back to COAST when it starts

    // TEST (2026-11-30): start where pin 4's score should end, at its goal point facing 180, and run from pin 5's
    // back-up on. Everything before it is skipped. TEST_FROM_PIN4_GOAL = false for the whole routine
    const bool fromPin4 = TEST_FROM_PIN4_GOAL || pin5OnlyTest;
    // PIN5 TEST from the loader, holding pin 5 (its grab skipped); with PIN5_TEST_FROM_PIN4 it starts as the test above
    const bool pin5FromLoader = pin5OnlyTest && !PIN5_TEST_FROM_PIN4;
    if (pin5FromLoader) {
        // PIN5 TEST (2026-12-02): against the loader as at the end of pin 5's grab, facing 90, pin 5 in the closed
        // claw; runs from pin 5's back-up toward goal 2 on
        subsystems::setClaw(false);
        pros::delay(20);
        chassis.setPose(PIN5_TEST_LOADER_X, PIN5_Y, PIN3_THETA); // twice: the odometry task can write over the first
        pros::delay(20);
        chassis.setPose(PIN5_TEST_LOADER_X, PIN5_Y, PIN3_THETA);
        runlog::print("[auton] PIN5 TEST: starting against the loader holding pin 5, (%.1f, %.1f) facing %.0f\n",
                    PIN5_TEST_LOADER_X, PIN5_Y, PIN3_THETA);
    } else if (fromPin4) {
        pros::delay(20);
        chassis.setPose(GOAL4_X, TEST_START_Y, GOAL3_THETA); // twice: the odometry task can write over the first
        pros::delay(20);
        chassis.setPose(GOAL4_X, TEST_START_Y, GOAL3_THETA);
        runlog::print("[auton] TEST: starting where pin 4's score ends (%.1f, %.1f) facing %.0f\n", GOAL4_X, TEST_START_Y,
                    GOAL3_THETA);
    }
    if (!fromPin4) { // (TEST_FROM_PIN4_GOAL and PIN5 TEST start at pin 4's goal: all of this is skipped)
        const double liftZeroUp = startOfRun();
        scorePreload(liftZeroUp);
        pin1();
        pin2();
        pins3And4();
    }

    // PIN5 TEST (2026-12-02): the robot starts against the loader holding pin 5, so its grab is skipped too
    std::uint32_t closed5At = pros::millis();
    if (!pin5FromLoader) closed5At = grabPin5();
    // 2026-11-30: everything after pin 5's grab (its score and pins 6-8) is off for now, STOP_AFTER_PIN5_GRAB; the
    // code below is unchanged and runs again when that is false
    if (STOP_AFTER_PIN5_GRAB) {
        pin5TryTowardGoal2();
        return;
    }

    // TEMPORARY (2026-12-03): the full run stops here, holding pin 5 at the loader, to measure points from. false = on
    if (STOP_AT_PIN5 && !pin5OnlyTest) {
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        leftMotors.brake();
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] STOP_AT_PIN5: stopped at (%.2f, %.2f) heading %.2f\n", runS(),
                    chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
        return;
    }
    scorePin5(closed5At);
    if (!pins6To8()) return; // (STOP_AFTER_PIN5_TURN)
    pin9();
    theEnd();
}

// Tests tab, "PIN5 TEST": from pin 5's back-up out of the loader on (pin 5's score, pins 6-8, pin 9). Place the robot
// against the loader facing it, as at the end of pin 5's grab, pin 5 in the claw (2026-12-02; it started where pin
// 4's score ends before). Since 2026-12-04 (PIN5_TEST_FROM_PIN4) it starts where pin 4's score ends again, at pin 4's
// goal facing 180, and runs pin 5's grab too. Refuses under field control
void pin5Test() {
    if (pros::competition::is_connected()) {
        runlog::print("[auton] PIN5 TEST refused: field control is connected\n");
        return;
    }
    pin5OnlyTest = true;
    skills();
    pin5OnlyTest = false;
}
