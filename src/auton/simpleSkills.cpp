// simpleSkills: the skills routine's route, done the plain way.
//
// Every step is one ordinary LemLib move (moveToPose, moveToPoint, turnToHeading, turnToPoint) that runs until
// LemLib itself ends it (it got there, or its time limit ran out), then the next step starts. Nothing else:
// no stall checks, no pushing on, no scoring early, no exact turns, no held drives, no creeping, no B resets.
//
// The only "smart" bit kept: when grabbing, the claw closes as soon as its distance sensor sees the pin.
//
// Selector: Qual tab, "simple67" (routine 4). Written 2026-12-03.
//
// Field frame (as in the skills routine): the robot starts at (0, 0) facing 0. Headings in degrees, clockwise positive:
// 0 = +y, 90 = +x, 180 = -y. Distances in inches. Lift heights in motor degrees.

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include "main.h"
#include "lemlib/pid.hpp" // the turn balance, switched off for this routine
#include "autons.hpp"
#include "macros.hpp"
#include "robot-config.hpp"
#include "runlog.hpp"
#include "subsystems.hpp"

namespace {

// ---------------------------------------------------------------------------------------------------------------
// LIFT HEIGHTS (the same as the skills routine's)
// ---------------------------------------------------------------------------------------------------------------
constexpr double LEVEL(int n) { return subsystems::CASCADE_ALLIANCE[n - 1] + subsystems::DRIVER_ALLIANCE_EXTRA_DEG; }
constexpr double PRELOAD_LIFT = 300;  // preload
constexpr double LEVEL1_LIFT = LEVEL(1); // 625: pins 1 and 6
constexpr double LEVEL2_LIFT = LEVEL(2); // 825: pins 2 and 7
constexpr double LEVEL3_LIFT = LEVEL(3); // 1025: pins 3 and 8
constexpr double LEVEL4_LIFT = LEVEL(4); // 1175: pin 4
constexpr double PIN5_LIFT = 400;     // pin 5 on goal 2
constexpr double LOAD_LIFT = subsystems::CASCADE_LOAD; // 90: where the lift waits while grabbing
constexpr int LIFT_SPEED_PCT = 80;

// ---------------------------------------------------------------------------------------------------------------
// POINTS (the same as the skills routine's)
// ---------------------------------------------------------------------------------------------------------------
// preload's goal
constexpr float PRELOAD_GOAL_X = -13.27, PRELOAD_GOAL_Y = 20.6, PRELOAD_GOAL_THETA = 0;
// pin 1, and goal 1 from the side (facing 90)
constexpr float PIN1_X = -33.88, PIN1_Y = 20.30, PIN1_THETA = -45;
constexpr float PIN1_GOAL_X = -11.3, PIN1_GOAL_Y = 22.5, PIN1_GOAL_THETA = 90;
// pin 2, and goal 1 from the front (facing 180)
constexpr float PIN2_X = -14.08, PIN2_Y = 44.48, PIN2_THETA = 47.5;
constexpr float PIN2_GOAL_X = -11.5, PIN2_GOAL_Y = 26, PIN2_GOAL_THETA = 180;
// pins 3 and 4 (from the loader), goal 1 from the front
constexpr float PIN34_GOAL_X = -11.5, PIN34_GOAL_Y = 22, PIN34_GOAL_THETA = 180;
constexpr float LOADER_HEADING = 90; // facing the loader

// ---------------------------------------------------------------------------------------------------------------
// DISTANCES
// ---------------------------------------------------------------------------------------------------------------
constexpr float BACK_OFF_GOAL_IN = 10;    // after the preload and pin 1
constexpr float BACK_TO_LOADER_LINE_IN = 25; // from goal 1 back to the loader's line, before pins 3 and 4
constexpr float BACK_TO_PIN5_LINE_IN = 24.25; // the same, before pin 5
constexpr float BACK_OFF_LOADER_IN = 11;  // after pins 3 and 4's grab
constexpr float LOADER_GRAB_MAX_IN = 19;  // a loader grab drives at most this far (stops when the claw sees the pin)
constexpr float PIN9_GRAB_MAX_IN = 23;    // pin 9 is deepest in the loader
// goal 2's side face, measured from where pin 5's grab ended
constexpr float GOAL2_BACK_IN = 22;       // straight back along the loader line to the turn spot
constexpr float GOAL2_HEADING = 211.6;    // turn here (clockwise) to face goal 2's side face
constexpr float GOAL2_DRIVE_IN = 8.9;     // then drive this far in to the goal
// the end, after pin 9
constexpr float END_STEP_BACK_IN = 8, END_STEP_LEFT_IN = 3;
constexpr float END_BACK_IN = 47;
constexpr float END_HEADING = 0;

// ---------------------------------------------------------------------------------------------------------------
// TIME LIMITS (ms). A drive the goal stops short of its point runs until its limit.
// ---------------------------------------------------------------------------------------------------------------
constexpr int GOAL_MS = 1500;
constexpr int PIN_MS = 2000;
constexpr int BACK_MS = 1500;
constexpr int LONG_BACK_MS = 2500; // the 47 in at the end
constexpr int TURN_MS = 1000;
constexpr int LOADER_GRAB_MS = 2500;
constexpr int STEP_MS = 1000;
constexpr int LEVEL4_SPEED = 102; // out of 127: pin 4's drive to the goal (80%)

// ---------------------------------------------------------------------------------------------------------------
// CLAW AND SCORING
// ---------------------------------------------------------------------------------------------------------------
constexpr std::uint32_t CATCH_AFTER_MS = 250; // the claw sensor is ignored this long after the claw opens
constexpr int INTAKE_AFTER_MS = 0;            // the intake keeps running this long after the claw closes (300 until 2026-12-06: stops at the grab now, as driver)
constexpr int PLACE_DOWN_PCT = 80;            // R1's lift-down speed
constexpr double START_TOGGLE_DEG = 360;      // toggleB's spin at the start (as the skills routine)

// ===============================================================================================================
// THE STEPS
// ===============================================================================================================
std::uint32_t startMs = 0;
float t() { return (pros::millis() - startMs) / 1000.0f; }
bool stop() { return autonStopAsked(); }

void log(const char* what) {
    const lemlib::Pose p = chassis.getPose();
    runlog::print("[simple t=%.1fs] %s: at (%.1f, %.1f) heading %.1f\n", t(), what, p.x, p.y, p.theta);
}

void liftTo(double deg) { cascade.move_absolute(deg, subsystems::rpm(LIFT_SPEED_PCT)); }

// straight back `in` along the heading the robot has now
void backUp(float in, int ms = BACK_MS) {
    if (stop()) return;
    const lemlib::Pose p = chassis.getPose();
    const float h = lemlib::degToRad(p.theta);
    chassis.moveToPoint(p.x - in * std::sin(h), p.y - in * std::cos(h), ms, {.forwards = false});
    chassis.waitUntilDone();
}

void turnTo(float heading, lemlib::AngularDirection direction = lemlib::AngularDirection::AUTO) {
    if (stop()) return;
    chassis.turnToHeading(heading, TURN_MS, {.direction = direction});
    chassis.waitUntilDone();
}

void face(float x, float y) {
    if (stop()) return;
    chassis.turnToPoint(x, y, TURN_MS);
    chassis.waitUntilDone();
}

// claw open, intake on, start `drive`; the claw closes when its sensor sees the pin (the drive stops there) or
// when the drive ends
void grab(const char* what, const std::function<void()>& drive) {
    if (stop()) return;
    subsystems::setClaw(true);
    xMotors.move_velocity(subsystems::rpm(100));
    const std::uint32_t opened = pros::millis();
    drive();
    bool saw = false;
    while (chassis.isInMotion() && !stop()) {
        const std::int32_t mm = clawSensor.get_distance();
        if (pros::millis() - opened >= CATCH_AFTER_MS && mm > 0 && mm <= subsystems::CLAW_CATCH_MM) {
            saw = true;
            chassis.cancelMotion();
            break;
        }
        pros::delay(10);
    }
    chassis.waitUntilDone();
    subsystems::setClaw(false);
    log(saw ? what : (std::string(what) + " (drive ended, claw closed anyway)").c_str());
    pros::delay(INTAKE_AFTER_MS);
    xMotors.brake();
}

// grab at a point, ending at a heading
void grabAt(const char* what, float x, float y, float theta) {
    grab(what, [=] { chassis.moveToPose(x, y, theta, PIN_MS); });
}

// grab straight ahead, `maxIn` at most (the loader)
void grabAhead(const char* what, float maxIn) {
    grab(what, [=] {
        const lemlib::Pose p = chassis.getPose();
        const float h = lemlib::degToRad(p.theta);
        chassis.moveToPoint(p.x + maxIn * std::sin(h), p.y + maxIn * std::cos(h), LOADER_GRAB_MS);
    });
}

// lift up, drive to the goal point, then R1's scoring motion (lift down onto the goal, claw opens)
// theta NAN: drive straight to the point (no final heading)
void scoreAt(const char* what, double lift, float x, float y, float theta, float maxSpeed = 127) {
    if (stop()) return;
    liftTo(lift);
    if (std::isnan(theta)) chassis.moveToPoint(x, y, GOAL_MS, {.maxSpeed = maxSpeed});
    else chassis.moveToPose(x, y, theta, GOAL_MS, {.maxSpeed = maxSpeed});
    chassis.waitUntilDone();
    if (stop()) return;
    xMotors.brake();
    macros::setPlaceDownPercent(PLACE_DOWN_PCT);
    macros::setPlaceFloorDeg(macros::NO_PLACE_FLOOR);
    macros::setPlaceClassic(false);
    macros::setPlaceOuttakePercent(0);
    macros::setPlaceAfterMs(0);
    macros::request(macros::Macro::PlaceRelease, true);
    pros::delay(20);
    while (macros::isBusy() && !stop()) pros::delay(10);
    log(what);
}

} // namespace

// ===============================================================================================================
// THE ROUTINE
// ===============================================================================================================
void simpleSkills() {
    startMs = pros::millis();
    chassis.setPose(0, 0, 0);
    pros::delay(20);
    chassis.setPose(0, 0, 0); // twice: the odometry task can write over the first
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

    // Alex's turn balance (2026-12-02: each side's own power in turns, set at start-up in main.cpp) is off for this
    // routine: turns get the same power on both sides, as plain LemLib. Put back at the end. (If the routine is cut
    // off, by the end of a match or Y in a test run, it stays off until the program restarts)
    const lemlib::TurnBalance savedBalance = lemlib::getTurnBalance();
    lemlib::setTurnBalance(lemlib::TURN_BALANCE_DEFAULT);

    // the colour toggle's start spin (as the skills routine)
    subsystems::pauseColourToggle(true);
    subsystems::spinTo(toggleB, toggleB.get_position() + START_TOGGLE_DEG, subsystems::rpm(100));
    subsystems::pauseColourToggle(false);

    // --- preload -------------------------------------------------------------------------------------------------
    scoreAt("preload scored", PRELOAD_LIFT, PRELOAD_GOAL_X, PRELOAD_GOAL_Y, PRELOAD_GOAL_THETA);
    backUp(BACK_OFF_GOAL_IN);
    liftTo(LOAD_LIFT);

    // --- pin 1 -> goal 1 (from the side) -------------------------------------------------------------------------
    grabAt("pin 1 grabbed", PIN1_X, PIN1_Y, PIN1_THETA);
    face(PIN1_GOAL_X, PIN1_GOAL_Y);
    scoreAt("pin 1 scored", LEVEL1_LIFT, PIN1_GOAL_X, PIN1_GOAL_Y, PIN1_GOAL_THETA);
    backUp(BACK_OFF_GOAL_IN);
    liftTo(LOAD_LIFT);

    // --- pin 2 -> goal 1 (from the front) ------------------------------------------------------------------------
    grabAt("pin 2 grabbed", PIN2_X, PIN2_Y, PIN2_THETA);
    face(PIN2_GOAL_X, PIN2_GOAL_Y);
    scoreAt("pin 2 scored", LEVEL2_LIFT, PIN2_GOAL_X, PIN2_GOAL_Y, PIN2_GOAL_THETA);

    // --- pin 3 -> goal 1: back to the loader's line, turn to it, grab, back off, face the goal, score ---------
    backUp(BACK_TO_LOADER_LINE_IN);
    liftTo(LOAD_LIFT);
    turnTo(LOADER_HEADING);
    grabAhead("pin 3 grabbed", LOADER_GRAB_MAX_IN);
    backUp(BACK_OFF_LOADER_IN);
    face(PIN34_GOAL_X, PIN34_GOAL_Y);
    scoreAt("pin 3 scored", LEVEL3_LIFT, PIN34_GOAL_X, PIN34_GOAL_Y, PIN34_GOAL_THETA);

    // --- pin 4 -> goal 1: the same, higher and a little slower ----------------------------------------------------
    backUp(BACK_TO_LOADER_LINE_IN);
    liftTo(LOAD_LIFT);
    turnTo(LOADER_HEADING);
    grabAhead("pin 4 grabbed", LOADER_GRAB_MAX_IN);
    backUp(BACK_OFF_LOADER_IN);
    face(PIN34_GOAL_X, PIN34_GOAL_Y);
    scoreAt("pin 4 scored", LEVEL4_LIFT, PIN34_GOAL_X, PIN34_GOAL_Y, PIN34_GOAL_THETA, LEVEL4_SPEED);

    // --- pin 5: back to the loader's line, turn to it, grab --------------------------------------------------------
    backUp(BACK_TO_PIN5_LINE_IN);
    liftTo(LOAD_LIFT);
    turnTo(LOADER_HEADING);
    grabAhead("pin 5 grabbed", LOADER_GRAB_MAX_IN);
    // goal 2's turn spot is measured from here, every cycle
    const lemlib::Pose pin5End = chassis.getPose();
    const float turnSpotX = pin5End.x - GOAL2_BACK_IN;
    const float turnSpotY = pin5End.y;

    // --- pins 5, 6, 7, 8 -> goal 2's side face; after each, grab the next (pins 6, 7, 8, 9) ------------------------
    // each: back to the turn spot, turn to face the goal, drive in and score, back out to the turn spot,
    // turn back to face the loader, grab the next pin
    const char* scored[] = {"pin 5 scored", "pin 6 scored", "pin 7 scored", "pin 8 scored"};
    const char* grabbed[] = {"pin 6 grabbed", "pin 7 grabbed", "pin 8 grabbed", "pin 9 grabbed"};
    const double lift[] = {PIN5_LIFT, LEVEL1_LIFT, LEVEL2_LIFT, LEVEL3_LIFT};
    for (int i = 0; i < 4 && !stop(); i++) {
        chassis.moveToPoint(turnSpotX, turnSpotY, BACK_MS, {.forwards = false});
        chassis.waitUntilDone();
        liftTo(lift[i]);
        turnTo(GOAL2_HEADING, lemlib::AngularDirection::CW_CLOCKWISE);
        const lemlib::Pose turned = chassis.getPose();
        const float h = lemlib::degToRad(GOAL2_HEADING);
        scoreAt(scored[i], lift[i], turned.x + GOAL2_DRIVE_IN * std::sin(h), turned.y + GOAL2_DRIVE_IN * std::cos(h),
                NAN);
        chassis.moveToPoint(turned.x, turned.y, BACK_MS, {.forwards = false});
        chassis.waitUntilDone();
        liftTo(LOAD_LIFT);
        turnTo(LOADER_HEADING, lemlib::AngularDirection::CCW_COUNTERCLOCKWISE);
        grabAhead(grabbed[i], GOAL2_BACK_IN + (i == 3 ? PIN9_GRAB_MAX_IN : LOADER_GRAB_MAX_IN));
    }

    // --- the end: step back and left, back out, face 0 -------------------------------------------------------------
    if (!stop()) {
        const lemlib::Pose at = chassis.getPose();
        chassis.moveToPose(at.x - END_STEP_BACK_IN, at.y + END_STEP_LEFT_IN, LOADER_HEADING, STEP_MS,
                           {.forwards = false});
        chassis.waitUntilDone();
        backUp(END_BACK_IN, LONG_BACK_MS);
        turnTo(END_HEADING);
    }
    lemlib::setTurnBalance(savedBalance);
    runlog::print("[simple] done in %.1f s\n", t());
}
