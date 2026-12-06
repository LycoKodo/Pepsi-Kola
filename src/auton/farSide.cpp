// FARSIDE: the far side match routine (Qual tab "farside", routine 3, the default). Its numbers are in
// farSideNumbers.hpp. What it shares with the skills routine (the Y stop button, waits, the scoring motion,
// back-ups, liftDrive) is in common.hpp.
//
// THE ROUTE. farSide() is at the bottom of this file and calls one function per step, in this order:
//   wiggleAndPreload   wiggle forward, back, forward; back off; drive to the goal lifting,     WIGGLE_*, FAR_GOAL1_*
//                      score, push while it scores, then home the lift to the grab height    FAR_PUSH_*
//   toTheTunnel        back off the goal, turn and drive to the run-up point, turn along      FAR_BACKOFF_X, FAR_SIDE_*
//                      the wall, drive in                                                     FAR_IN_*
//   intoTheTunnel      close the claw, turn back to the tunnel heading, "drives a little"     FAR_OUT_THETA,
//                      in intaking until the claw sensor sees the pin                         FAR_AFTER_*, FAR_GOT_PIN_MM
//   backOut            spin to FAR_BACK45_THETA with the lift going up, straight back          FAR_BACK45_*, FAR_SCORE2_BACK_IN
//   scoreTunnelPin     turn to the goal, drive there lifting to level 1, score, push           FAR_SCORE2_*
// Teaching runs (hold A + X or A + Y): the run stops by itself after the turn numbered there (settleTurn counts them)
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
#include "farSideNumbers.hpp"

using namespace auton;

namespace {

// waitMove with an early exit: also ends the move (HOLD stops it) as soon as the robot is within `within` in of
// (x, y)
void waitMoveWithin(float x, float y, float within) {
    const lemlib::Pose to(x, y);
    while (chassis.isInMotion() && chassis.getPose().distance(to) > within) {
        if (stopAsked()) break;
        pros::delay(10);
    }
    chassis.cancelMotion(); // (nothing to cancel if it already ended)
    chassis.waitUntilDone();
}

// a check after a step: true = Y was pressed in a test run, end the routine here (the name is kept from when this
// paused after every movement)
bool teachPause(const char*) { return stopAsked(); }

// ---- slow, exact moves for the wall pin (farSide) ------------------------------------------------------------------
// A turn on the spot with LemLib's own turn, not the team's wrapper: the wrapper gives a turn under SMALL_TURN_DEG a
// minimum speed, and LemLib then ends that turn the moment it crosses the target, still spinning. Without it the
// turn settles before it ends. Waits, and prints what it did
void settleTurn(const char* what, float heading, int timeoutMs, int minSpeed = 0, float exitDeg = FAR_TURN_EXIT_DEG) {
    const float before = chassis.getPose().theta;
    const std::uint32_t start = pros::millis();
    if (stopAsked()) return;
    // (the early exit range is exitDeg since 2026-12-06; every turn with a min speed then passed FAR_TURN_EXIT_DEG)
    if (minSpeed > 0) chassis.lemlib::Chassis::turnToHeading(heading, timeoutMs, {.minSpeed = static_cast<float>(minSpeed), .earlyExitRange = exitDeg});
    else chassis.lemlib::Chassis::turnToHeading(heading, timeoutMs);
    // early exit: ends the turn (HOLD stops it) once within FAR_TURN_EXIT_DEG, instead of waiting for it to settle
    pros::delay(10); // the turn's task starts
    while (chassis.isInMotion() && std::fabs(lemlib::angleError(heading, chassis.getPose().theta, false)) > exitDeg) {
        if (stopAsked()) break;
        pros::delay(10);
    }
    chassis.cancelMotion(); // (nothing to cancel if it already ended)
    chassis.waitUntilDone();
    runlog::print("[auton t=%.1fs] %s: turn to %.1f, heading %.1f -> %.1f after %u ms\n", runS(), what, heading, before,
                chassis.getPose().theta, static_cast<unsigned>(pros::millis() - start));
    if (teachRun && !testStopped && ++teachTurns == teachStopAfterTurn) {
        testStopped = true; // every check after this ends the routine
        const lemlib::Pose at = chassis.getPose();
        runlog::print("[auton] TEACH: stopped after turn %d (%s) at (%.2f, %.2f) heading %.1f. Push it by hand from "
                    "here, a tap of Y at each key step\n", teachTurns, what, at.x, at.y, at.theta);
        master.rumble("..");
    }
}

// Drive slowly forward along the straight line that runs through (x, y) in the direction `heading`, and stop when
// the robot is level with (x, y) (or, with stopOnPin, as soon as the claw sensor sees a pin). Both sides run at
// FAR_FORWARD_RPM on the motors' own speed control; the heading wanted is `heading`, turned toward the line by
// FAR_PIN_LINE_DEG_PER_IN for every inch the robot is to one side of it. HOLD stops it. Prints where it ended and,
// after that, a trace of the drive (one [pin] line per FAR_TRACE_MS)
void lineDrive(const char* what, float x, float y, float heading, int maxMs, bool stopOnPin) {
    const float rad = lemlib::degToRad(heading);
    const lemlib::Pose to(x, y);
    struct Sample { std::uint16_t ms; float ahead, side, heading; };
    static Sample trace[FAR_TRACE_MAX];
    int traceCount = 0;
    std::uint32_t traceAt = 0;
    float worstOff = 0;
    const char* why = "time limit";
    const std::uint32_t start = pros::millis();
    while (pros::millis() - start < static_cast<std::uint32_t>(maxMs)) {
        if (stopAsked()) {
            why = "stopped by Y";
            break;
        }
        if (stopOnPin) {
            const std::int32_t mm = clawSensor.get_distance();
            if (mm > 0 && mm <= subsystems::CLAW_CATCH_MM) {
                why = "sensor saw the pin";
                break;
            }
        }
        const lemlib::Pose now = chassis.getPose();
        // inches still to go along the line, and inches to the RIGHT of it (negative: left)
        const float ahead = (to.x - now.x) * std::sin(rad) + (to.y - now.y) * std::cos(rad);
        const float side = (now.x - to.x) * std::cos(rad) - (now.y - to.y) * std::sin(rad);
        if (ahead <= FAR_LINE_STOP_EARLY_IN) { // HOLD takes about this far to stop it from the slow speed
            why = "reached the point";
            break;
        }
        const float want = heading - std::clamp(side * FAR_PIN_LINE_DEG_PER_IN, -FAR_PIN_LINE_MAX_DEG,
                                                FAR_PIN_LINE_MAX_DEG);
        // off = heading minus the heading wanted, so a robot turned left of it (negative) gets more left side
        const float off = lemlib::angleError(now.theta, want, false);
        if (std::fabs(off) > std::fabs(worstOff)) worstOff = off;
        if (traceCount < FAR_TRACE_MAX && pros::millis() - traceAt >= FAR_TRACE_MS) {
            traceAt = pros::millis();
            trace[traceCount++] = {static_cast<std::uint16_t>(traceAt - start), ahead, side, now.theta};
        }
        // Speed: ramp up over FAR_LINE_RAMP_MS, and slow down with the distance left, never under FAR_LINE_MIN_RPM.
        // At a flat 120 rpm (2026-11-27) the left side started late, which swung the heading 22 deg left in the
        // first 0.3 s, and the robot ran 0.8 to 1.9 in past every point before HOLD stopped it. That, with the
        // steering fighting it, was the S-curve that knocked all three pieces over
        const float ramp = std::min(1.0f, static_cast<float>(pros::millis() - start) / FAR_LINE_RAMP_MS);
        const float rpm = std::max(FAR_LINE_MIN_RPM, std::min(FAR_LINE_MAX_RPM * ramp, ahead * FAR_LINE_RPM_PER_IN));
        // steering is scaled with the speed, so it cannot spin the robot round while it is barely moving
        const float steer = std::clamp(off * FAR_FORWARD_HOLD_RPM_PER_DEG, -FAR_FORWARD_HOLD_MAX_RPM,
                                       FAR_FORWARD_HOLD_MAX_RPM) * (rpm / FAR_LINE_MAX_RPM);
        leftMotors.move_velocity(rpm - steer);
        rightMotors.move_velocity(rpm + steer);
        pros::delay(10);
    }
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    pros::delay(FAR_STOP_MS); // let it stop before the next move reads the pose
    const lemlib::Pose end = chassis.getPose();
    runlog::print("[auton] %s to (%.2f, %.2f) along %.1f: %s after %u ms; ended (%.2f, %.2f) heading %.1f, %.2f in from "
                "the point, worst steering error %.1f deg, sensor %d mm\n",
                what, x, y, heading, why, static_cast<unsigned>(pros::millis() - start), end.x, end.y, end.theta,
                end.distance(to), worstOff, static_cast<int>(clawSensor.get_distance()));
    for (int k = 0; FAR_PRINT_TRACE && k < traceCount; k++)
        runlog::print("[pin] %s t=%u ahead=%.2f side=%+.2f heading=%.1f\n", what, static_cast<unsigned>(trace[k].ms),
                    trace[k].ahead, trace[k].side, trace[k].heading);
}

// Drive slowly forward `inches`, easing the heading round from `fromDeg` at the start to `toDeg` at the end (a
// gentle arc). Speed as lineDrive: ramped up, slowed with the distance left. The two sides are driven apart by
// what the turn itself needs (from the arc and FAR_HALF_TRACK_IN) plus a correction for the heading error. HOLD
// stops it. Prints where it ended, then a trace (one [pin] line per FAR_TRACE_MS: ms, inches left, heading wanted,
// heading)
void easeDrive(const char* what, float inches, float fromDeg, float toDeg, int maxMs, std::int32_t stopMm = 0,
               int intakeAfterMs = -1, bool pushRightOnStall = false) {
    const lemlib::Pose from = chassis.getPose();
    const float radPerIn = lemlib::degToRad(toDeg - fromDeg) / inches;
    struct Sample { std::uint16_t ms; float left, want, heading; };
    static Sample trace[FAR_TRACE_MAX];
    int traceCount = 0;
    std::uint32_t traceAt = 0;
    float worstOff = 0;
    const char* why = "time limit";
    int stalledMs = 0;
    const std::uint32_t start = pros::millis();
    while (pros::millis() - start < static_cast<std::uint32_t>(maxMs)) {
        if (stopAsked()) {
            why = "stopped by Y";
            break;
        }
        if (pushRightOnStall) { // stalled: hold the left side, push the right side alone
            const bool still = std::fabs(leftMotors.get_actual_velocity()) < FAR_DRIVE_STALL_RPM &&
                               std::fabs(rightMotors.get_actual_velocity()) < FAR_DRIVE_STALL_RPM;
            stalledMs = still && pros::millis() - start >= FAR_DRIVE_STALL_IGNORE_MS ? stalledMs + 10 : 0;
            const std::int32_t seenMm = clawSensor.get_distance();
            if (stalledMs >= FAR_DRIVE_STALL_MS && seenMm > 0 && seenMm <= FAR_STALL_SEES_MM) {
                why = "stalled with a pin or cup in the claw, no push";
                break;
            }
            if (stalledMs >= FAR_DRIVE_STALL_MS) {
                why = "stalled, then pushed the right side (time limit)";
                const float h0 = chassis.getPose().theta;
                const std::uint32_t pushAt = pros::millis();
                leftMotors.brake(); // HOLD
                rightMotors.move(FAR_STALL_RIGHT_POWER);
                while (pros::millis() - pushAt < static_cast<std::uint32_t>(FAR_STALL_RIGHT_MS) && !stopAsked()) {
                    const std::int32_t mm = clawSensor.get_distance();
                    if (stopMm > 0 && mm > 0 && mm <= stopMm) {
                        why = "stalled, then pushed the right side (sensor saw the pin)";
                        break;
                    }
                    pros::delay(10);
                }
                runlog::print("[auton t=%.1fs] %s: stalled at %u ms, right side pushed %u ms, heading %.1f -> %.1f\n",
                            runS(), what, static_cast<unsigned>(pushAt - start),
                            static_cast<unsigned>(pros::millis() - pushAt), h0, chassis.getPose().theta);
                break;
            }
        }
        // the intake comes on this far into the drive, once the robot is already moving forward
        if (intakeAfterMs >= 0 && pros::millis() - start >= static_cast<std::uint32_t>(intakeAfterMs)) {
            xMotors.move_velocity(subsystems::rpm(100));
            intakeAfterMs = -1;
        }
        if (stopMm > 0) { // the claw sensor sees the pin this close: got it, move on
            const std::int32_t mm = clawSensor.get_distance();
            if (mm > 0 && mm <= stopMm) {
                why = "sensor saw the pin";
                pinInWatch(); // (stops the intake if it is on: FAR_STOP_INTAKE_WHEN_IN)
                break;
            }
        }
        const lemlib::Pose now = chassis.getPose();
        // progress along the heading it started on, SIGNED: going backward counts as negative. (It was the plain
        // distance from the start, so when the robot was shoved 2.5 in BACKWARD at the start of a push, which the
        // traces of 2026-11-27 show every time the intake comes on against the pin, that read as 2.5 in of
        // progress.)
        const float gone = (now.x - from.x) * std::sin(lemlib::degToRad(fromDeg)) +
                           (now.y - from.y) * std::cos(lemlib::degToRad(fromDeg));
        const float left = inches - gone;
        if (left <= FAR_LINE_STOP_EARLY_IN) {
            why = "went the distance";
            break;
        }
        const float want = fromDeg + (toDeg - fromDeg) * std::clamp(gone / inches, 0.0f, 1.0f);
        const float off = lemlib::angleError(now.theta, want, false); // heading minus the heading wanted
        if (std::fabs(off) > std::fabs(worstOff)) worstOff = off;
        if (traceCount < FAR_TRACE_MAX && pros::millis() - traceAt >= FAR_TRACE_MS) {
            traceAt = pros::millis();
            trace[traceCount++] = {static_cast<std::uint16_t>(traceAt - start), left, want, now.theta};
        }
        const float ramp = std::min(1.0f, static_cast<float>(pros::millis() - start) / FAR_LINE_RAMP_MS);
        const float rpm = std::max(FAR_LINE_MIN_RPM, std::min(FAR_LINE_MAX_RPM * ramp, left * FAR_LINE_RPM_PER_IN));
        // + steer turns left (the heading falls). The arc's own share: a heading falling radPerIn per inch needs
        // the sides this far apart at this speed
        const float arc = -radPerIn * FAR_HALF_TRACK_IN * rpm;
        const float fix = std::clamp(off * FAR_FORWARD_HOLD_RPM_PER_DEG, -FAR_FORWARD_HOLD_MAX_RPM,
                                     FAR_FORWARD_HOLD_MAX_RPM) * (rpm / FAR_LINE_MAX_RPM);
        leftMotors.move_velocity(rpm - arc - fix);
        rightMotors.move_velocity(rpm + arc + fix);
        pros::delay(10);
    }
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    pros::delay(FAR_STOP_MS);
    const lemlib::Pose end = chassis.getPose();
    runlog::print("[auton] %s, %.1f in easing %.1f -> %.1f: %s after %u ms; went %.2f in, ended (%.2f, %.2f) heading %.1f, "
                "worst heading error %.1f deg, sensor %d mm\n",
                what, inches, fromDeg, toDeg, why, static_cast<unsigned>(pros::millis() - start), end.distance(from),
                end.x, end.y, end.theta, worstOff, static_cast<int>(clawSensor.get_distance()));
    for (int n = 0; FAR_PRINT_TRACE && n < traceCount; n++)
        runlog::print("[pin] %s t=%u left=%.2f want=%.1f heading=%.1f\n", what, static_cast<unsigned>(trace[n].ms),
                    trace[n].left, trace[n].want, trace[n].heading);
}

// (2026-12-06) the drive already started ends (or the robot stalls on the goal) WITHOUT scoring; then the robot drives
// in, held on `theta` at FAR_PUSH_POWER, for pushMs; only then does the score start (the push while scoring carries
// on through it). eachTick runs every 10 ms of the drive. withinIn > 0: ended further than that from (goalX, goalY),
// it is not on the goal: no push and no score, the pin stays in the claw (as scoreStallWithinIn). @return scored
bool driveInThenScore(const char* what, float theta, int pushMs, const std::function<void()>& eachTick = nullptr,
                      float goalX = 0, float goalY = 0, float withinIn = 0) {
    const std::uint32_t driveStart = pros::millis();
    int stillMs = 0;
    while (chassis.isInMotion() && !stopAsked()) {
        if (eachTick) eachTick();
        const bool still = std::fabs(leftMotors.get_actual_velocity()) < SCORE_STALL_RPM &&
                           std::fabs(rightMotors.get_actual_velocity()) < SCORE_STALL_RPM;
        stillMs = still && pros::millis() - driveStart >= SCORE_STALL_IGNORE_MS ? stillMs + 10 : 0;
        if (stillMs >= SCORE_STALL_MS) break;
        pros::delay(10);
    }
    chassis.cancelMotion();
    chassis.waitUntilDone();
    if (eachTick) eachTick();
    const lemlib::Pose reached = chassis.getPose();
    const float away = reached.distance(lemlib::Pose(goalX, goalY));
    if (withinIn > 0 && away > withinIn) {
        runlog::print("[auton t=%.1fs] %s: drive %s %.1f in from the goal at (%.2f, %.2f) heading %.1f: not scoring "
                      "there (over %.0f in out), the pin stays in the claw\n", runS(), what,
                      stillMs >= SCORE_STALL_MS ? "stalled" : "ended", away, reached.x, reached.y, reached.theta,
                      withinIn);
        return false;
    }
    const std::uint32_t pushStart = pros::millis();
    while (pros::millis() - pushStart < static_cast<std::uint32_t>(pushMs) && !stopAsked()) {
        if (eachTick) eachTick();
        const float off = lemlib::angleError(theta, chassis.getPose().theta, false);
        const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
        leftMotors.move(FAR_PUSH_POWER + turn);
        rightMotors.move(FAR_PUSH_POWER - turn);
        pros::delay(10);
    }
    runlog::print("[auton t=%.1fs] %s: drive %s at (%.2f, %.2f) after %lu ms, then in %d ms first: (%.2f, %.2f) "
                  "heading %.1f; scoring now\n", runS(), what, stillMs >= SCORE_STALL_MS ? "stalled" : "ended",
                  reached.x, reached.y, static_cast<unsigned long>(pushStart - driveStart), pushMs,
                  chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
    if (stopAsked()) return false;
    startScore(); // the push while scoring keeps it in while the lift comes down
    return true;
}

void farPushWhileScoring(const char* what, float theta) {
    if (!FAR_PUSH_WHILE_SCORING) return;
    // (2026-12-06, 22:40 run) no score under way (the drive ended too far out and did not score): no push. That run's
    // push drove the robot 45 in across the field at full power with the pin still in the claw
    if (!macros::isBusy()) {
        runlog::print("[auton t=%.1fs] %s: no score under way, no push\n", runS(), what);
        return;
    }
    const std::uint32_t pushStart = pros::millis();
    while ((macros::isBusy() || pros::millis() - pushStart < static_cast<std::uint32_t>(FAR_PUSH_MIN_MS)) &&
           pros::millis() - pushStart < static_cast<std::uint32_t>(std::max(PRELOAD_PUSH_MAX_MS, FAR_PUSH_MIN_MS)) &&
           !stopAsked()) {
        const float off = lemlib::angleError(theta, chassis.getPose().theta, false); // + = clockwise
        const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
        leftMotors.move(FAR_PUSH_POWER + turn);
        rightMotors.move(FAR_PUSH_POWER - turn);
        pros::delay(10);
    }
    leftMotors.brake();
    rightMotors.brake();
    // (2026-12-06) where the push ended: pressed on the goal the robot's x is the goal's own place, the one fixed
    // thing near the tunnel. Logged to see whether it moves from field to field and run to run (the sweep jammed on
    // a new field)
    runlog::print("[auton t=%.1fs] %s: pushed in %lu ms while scoring, ended (%.2f, %.2f) heading %.1f\n", runS(), what,
                static_cast<unsigned long>(pros::millis() - pushStart), chassis.getPose().x, chassis.getPose().y,
                chassis.getPose().theta);
}

} // namespace

namespace {

// the wiggle (forward, back, forward), back off, then the preload: to the goal lifting on the way, score, push while
// it scores, and home the lift to the grab height. false = the run was stopped (Y, or a teaching run's stop)
bool wiggleAndPreload() {
    // the wiggle: forward, back, forward again (the last one longer). (toggleA's 720 deg spin after it was tried
    // and taken out)
    const int powers[] = {WIGGLE_POWER, -WIGGLE_POWER, WIGGLE_POWER};
    const int times[] = {WIGGLE_MS, WIGGLE_BACK_MS, WIGGLE_LAST_MS};
    for (int i = 0; i < 3; ++i) {
        if (stopAsked()) return false;
        leftMotors.move(powers[i]);
        rightMotors.move(powers[i]);
        pros::delay(times[i]);
        if (i == 1) { // after the back: stopped WIGGLE_PAUSE_MS before going in again (2026-12-03)
            leftMotors.brake(); // HOLD
            rightMotors.brake();
            pros::delay(WIGGLE_PAUSE_MS);
        }
    }
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    if (teachPause("the wiggle")) return false;

    // back off, then to the first goal lifting to 300 on the way, and score there
    if (FAR_PRELOAD_LINEUP) {
        // (2026-12-06, after the 22:16 run) back onto the taught line to the goal (FAR_GOAL1_*), turn to its heading
        // with the lift going up, then straight along it into the goal. See FAR_PRELOAD_LINEUP
        const lemlib::Pose at = chassis.getPose();
        const lemlib::Pose onLine(at.x, FAR_GOAL1_LINE_Y_AT_0 + at.x * 0.0472f); // cot(87.3)
        driveBack(at.distance(onLine), FAR_LINEUP_BACK_TIMEOUT_MS, nullptr, 0, BACK_EXIT_WITHIN_IN, BACK_MIN_SPEED,
                  &onLine);
        if (teachPause("the first back-off")) return false;
        cascade.move_absolute(FAR_GOAL1_LIFT_DEG, subsystems::rpm(LIFT_PERCENT));
        settleTurn("onto the preload goal's line", FAR_GOAL1_THETA, FAR_GOAL1_TURN_TIMEOUT_MS);
        if (stopAsked()) return false;
        chassis.moveToPoint(FAR_GOAL1_X, FAR_GOAL1_Y, TO_FAR_GOAL1_TIMEOUT_MS, {.forwards = true});
    } else {
    driveBack(FAR_BACK_IN, FAR_BACK_TIMEOUT_MS);
    if (teachPause("the first back-off")) return false;
    // scored the way skills scores its preload (2026-12-03): the drive starts, the lift follows LIFT_DELAY_MS into
    // it, and the score lets go with no outtake and waits its 0.3 s (scoreNoOuttake). (Was liftDrive: the lift up as
    // the drive started, and the score's outtake)
    chassis.moveToPose(FAR_GOAL1_X, FAR_GOAL1_Y, FAR_GOAL1_THETA, TO_FAR_GOAL1_TIMEOUT_MS, {.forwards = true});
    pros::delay(LIFT_DELAY_MS);
    cascade.move_absolute(FAR_GOAL1_LIFT_DEG, subsystems::rpm(LIFT_PERCENT));
    }
    scoreNoOuttake = true;
    if (FAR_PRELOAD_DRIVE_IN_FIRST_MS > 0) // (2026-12-06, "drive it forward before the pin goes down, not after")
        driveInThenScore("preload", FAR_GOAL1_THETA, FAR_PRELOAD_DRIVE_IN_FIRST_MS);
    else
    // (2026-12-06) FAR_PRELOAD_SCORE_EARLY_IN: the score waits until the robot is on the goal
    waitPoseThenScore(FAR_GOAL1_X, FAR_GOAL1_Y, FAR_GOAL1_THETA, nullptr, POSE_EXIT_WITHIN_IN,
                      FAR_PRELOAD_SCORE_EARLY_IN);
    farPushWhileScoring("preload", FAR_GOAL1_THETA);
    scoreNoOuttake = false;
    finishScore(true); // the full 0.3 s wait before backing off, as skills' first goal
    // B's lift homing after the preload (2026-12-03): down to the bottom stop, both motors zeroed there, then up to
    // CASCADE_LOAD. It runs in the macro task while the robot drives on. farSide never homed the lift: on 2026-12-03
    // motor A slipped 100 deg away from B at this score and stayed off for the rest of the run, and the next score
    // let go without the lift going up
    if (FAR_HOME_LIFT_AFTER_PRELOAD) {
        // the height it comes back up to is said here (2026-12-06), not left to whatever is waiting: in two test
        // runs started straight after the program came up, the start-up B reset had been cut short by the run and
        // its height (290, the driver's) was still waiting, so this homing went up to 290 and the claw went into
        // the tunnel 200 too high (practice_1206.log: "zeroed, up to 290", no pin both times)
        macros::setResetLiftDeg(FAR_GRAB_LIFT_DEG);
        macros::request(macros::Macro::HomeLift, true);
        runlog::print("[auton t=%.1fs] lift homing after the preload\n", runS());
    }
    if (teachPause("the drive to the goal and the score")) return false;
    return true;
}

// back off the goal, to the run-up point, turn along the wall, and the drive in. false = stopped
bool toTheTunnel() {
    // THE WALL PIN, the way it was shown by hand on 2026-11-27 (Y-button marks, robot pushed from the start
    // position). The pin sits in a narrow gap ("the tunnel") with another piece just left of it. The robot comes
    // in from the side, facing along the wall, and turns left into the gap: the turn swings the robot's front-left
    // edge across and knocks the other piece away, and leaves the robot pointing up the tunnel. The marks:
    //   4  (9.25, -2.54) facing 86.9   alongside, about to turn        = FAR_SIDE_*
    //   5  (9.73, -0.94) facing 36.6   turned: the edge has swept the other piece away
    //   6  (11.31, -0.90) facing 31.7  facing the pin                  = FAR_MOUTH_*
    //   7  (11.80, -0.24) facing 31.3  pushed in with the intake spinning: the pin intakes  = FAR_PIN1_*
    // Between 5 and 6 the robot was slid 1.4 in sideways by hand, which it cannot drive. So from mark 4 it turns
    // to face mark 6, drives the 2.6 in to it, turns to the tunnel's heading and drives in: the same poses at 4, 6
    // and 7, with the sweep made by the two turns. Mark 5 is not used.
    // Getting to mark 4 from the goal was not shown (the start of the recording stood in for it), so this is a
    // guess: straight back off the goal to x = FAR_BACKOFF_X, across to a point FAR_SIDE_RUNUP_IN short of mark 4,
    // turn to face along the wall, and run up to mark 4 on a straight line.
    // Tried before, all missed: back 9 in, turn to 45, 16 in forward with no steering (veered 4 to 10 deg left,
    // once swung 72 deg round its right side on the wall), a timed right-side nudge, a swing to 35 / 10, and a
    // straight drive up the line through (13.51, -0.13) at 30.9 (reached the point but 12 deg left of the
    // heading, and took the piece on the left)
    {
        const lemlib::Pose at = chassis.getPose();
        const std::uint32_t start = pros::millis();
        chassis.moveToPoint(FAR_BACKOFF_X, at.y, FAR_LINEUP_TIMEOUT_MS, {.forwards = false});
        waitMoveWithin(FAR_BACKOFF_X, at.y, FAR_LINEUP_EXIT_IN); // early exit (was LemLib's own 0.5 in)
        if (stopAsked()) return false;
        const lemlib::Pose end = chassis.getPose();
        runlog::print("[auton t=%.1fs] back off the goal to x %.1f: ended (%.2f, %.2f) heading %.1f after %u ms\n", runS(),
                    FAR_BACKOFF_X, end.x, end.y, end.theta, static_cast<unsigned>(pros::millis() - start));
    }
    const float sideRad = lemlib::degToRad(FAR_SIDE_THETA);
    const float runupX = FAR_SIDE_X - FAR_SIDE_RUNUP_IN * std::sin(sideRad);
    const float runupY = FAR_SIDE_Y - FAR_SIDE_RUNUP_IN * std::cos(sideRad);
    {
        const lemlib::Pose at = chassis.getPose();
        settleTurn("to the run-up", lemlib::radToDeg(std::atan2(runupX - at.x, runupY - at.y)), FAR_TURN1_TIMEOUT_MS);
        if (stopAsked()) return false;
        const std::uint32_t start = pros::millis();
        chassis.moveToPoint(runupX, runupY, FAR_RUNUP_TIMEOUT_MS, {.forwards = true, .maxSpeed = FAR_RUNUP_MAX_SPEED});
        waitMoveWithin(runupX, runupY, FAR_LINEUP_EXIT_IN); // early exit (was LemLib's own 0.5 in)
        if (stopAsked()) return false;
        const lemlib::Pose end = chassis.getPose();
        runlog::print("[auton t=%.1fs] run-up point (%.2f, %.2f): ended (%.2f, %.2f) heading %.1f, %.2f in off, after %u ms\n", runS(),
                    runupX, runupY, end.x, end.y, end.theta, end.distance(lemlib::Pose(runupX, runupY)),
                    static_cast<unsigned>(pros::millis() - start));
    }
    settleTurn("along the wall", FAR_SIDE_TURN_THETA, FAR_TURN1_TIMEOUT_MS, 0, FAR_SIDE_TURN_CHAINED ? FAR_TURN_EXIT_DEG : -1);
    if (stopAsked()) return false;
    if (FAR_STOP_BEFORE_DRIVE_IN) { // (2026-12-06) the routine ends here, facing along the wall, lined up to drive in
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        const lemlib::Pose at = chassis.getPose();
        runlog::print("[auton t=%.1fs] STOP before the drive in (FAR_STOP_BEFORE_DRIVE_IN) at (%.2f, %.2f) heading %.1f\n",
                      runS(), at.x, at.y, at.theta);
        return false;
    }
    // FROM HERE: TAUGHT BY HAND (2026-11-27, second teaching run). The routine was stopped right here, after the
    // turn above, at (-1.37, -4.42) facing 87.0, and the robot was pushed through the rest with a tap of Y at each
    // step:
    //   1  (11.23, -2.20) facing 89.3   drives in
    //   2  (10.91, 0.60) facing 33.5    turns, and gets the pin out
    //   3  (11.89, 1.30) facing 23.0    gets the pin (the intake is spinning before this)
    //   4  (12.15, 1.98) facing 14.8    "proofing": a slight turn more, to make sure of the pin
    // From 1 to 4 the hand moved the robot 4.3 in almost straight (toward 12 deg) while turning it left through 75
    // deg. A robot cannot slide sideways like that, so it does the same thing as: stop the drive in at a point
    // 0.8 in short of mark 1 (FAR_IN_*), turn on the spot to mark 2's heading, then one slow push forward of
    // FAR_PUSH_IN that eases the heading round from mark 2's to mark 4's. That ends on mark 4 exactly and passes
    // within about 0.3 in of mark 3. Mark 2's position is the one thing it does not reproduce: the robot turns
    // 2.2 in short of it and 1.8 in to its right, and makes that up during the push.
    // What this replaces (untaught guesses of 2026-11-27): a drive to an "alongside" point, a turn toward a
    // "mouth" point, a slow drive to it, a turn "up the tunnel" and a slow drive in, which S-curved and knocked
    // all three pieces over.
    {
        const std::uint32_t start = pros::millis();
        chassis.moveToPoint(FAR_IN_X, FAR_IN_Y, FAR_RUNUP_TIMEOUT_MS, {.forwards = true, .maxSpeed = FAR_RUNUP_MAX_SPEED});
        waitMoveWithin(FAR_IN_X, FAR_IN_Y, FAR_DRIVE_IN_CHAINED ? FAR_DRIVE_IN_EXIT_IN : -1); // -1: no early exit
        if (stopAsked()) return false;
        const lemlib::Pose end = chassis.getPose();
        runlog::print("[auton t=%.1fs] drives in (%.2f, %.2f): ended (%.2f, %.2f) heading %.1f, %.2f in off, after %u ms\n", runS(),
                    FAR_IN_X, FAR_IN_Y, end.x, end.y, end.theta, end.distance(lemlib::Pose(FAR_IN_X, FAR_IN_Y)),
                    static_cast<unsigned>(pros::millis() - start));
    }
    if (FAR_STOP_AFTER_DRIVE_IN) { // (everything after the drive in is off for now, 2026-12-03)
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] STOP after the drive in (FAR_STOP_AFTER_DRIVE_IN)\n", runS());
        return false;
    }
    return true;
}

// close the claw, turn back to the tunnel heading, and "drives a little" in, intaking, until the claw sensor sees the
// pin. closedAtOut: millis() when the claw closed for the last move. false = stopped
bool intoTheTunnel(std::uint32_t& closedAtOut) {
    // The claw CLOSES here, after the drive in, and stays closed through the turn and into the tunnel (asked for
    // on 2026-11-27 after the first run of this section, which went in with it open, L1's way). The scoring
    // motion left it open; that motion must be over first, or the two would fight over the claw
    while (macros::isRunning(macros::Macro::PlaceRelease) && !stopAsked()) pros::delay(10);
    if (stopAsked()) return false;
    if (FAR_GRAB_TURN) {
        // (2026-12-03) from the drive in: one turn to FAR_GRAB_THETA, then the claw closes and it goes in and grabs
        // (the same slow drive as "drives a little", FAR_GRAB_IN at most). Replaces the pin-out turn and the turn
        // back to the tunnel below, which stay as they were with FAR_GRAB_TURN = false
        settleTurn("to the grab", FAR_GRAB_THETA, FAR_TURN1_TIMEOUT_MS);
        if (stopAsked()) return false;
    } else {
    grabClose();
    // The turn that gets the pin out goes FAR_OUT_EXTRA_DEG further left than mark 2's heading, then comes back to
    // it before the push ("turn more, like 15 degrees more, before turning back and going forward to get the
    // pin", 2026-11-27). In a teaching run the stop comes after the first of the two
    // nearly a turn on the spot, creeping forward a fraction of an inch while it turns left (FAR_SWEEP_*,
    // 2026-11-27; a plain turn on the spot and a wide forward curve were tried).
    // Ends when the heading reaches the target or FAR_OUT_TURN_TIMEOUT_MS is up. Skipped with FAR_SWEEP_ON false
    if (FAR_SWEEP_ON) {
        const float target = FAR_OUT_THETA - FAR_OUT_EXTRA_DEG;
        const float startHeading = chassis.getPose().theta;
        const lemlib::Pose startPose = chassis.getPose();
        const std::uint32_t start = pros::millis();
        // the sweep assist (FAR_SWEEP_ASSIST, by the powers above): more power while it turns slowly, a straight
        // back-off and the turn again when it hardly turns at all. Off = the two powers and nothing else, as before
        const std::uint32_t limitMs =
            static_cast<std::uint32_t>(FAR_SWEEP_ASSIST ? FAR_SWEEP_ASSIST_TIMEOUT_MS : FAR_OUT_TURN_TIMEOUT_MS);
        int boost = 0, topBoost = 0, backs = 0, stuckMs = 0;
        float windowHeading = startHeading;        // the heading at the start of the window being timed
        std::uint32_t windowStart = start;
        std::uint32_t judgeFrom = start + FAR_SWEEP_SPINUP_MS; // nothing is judged before this
        while (pros::millis() - start < limitMs && !stopAsked()) {
            const float theta = chassis.getPose().theta;
            const float toGo = -lemlib::angleError(target, theta, false); // deg still to turn, counter-clockwise
            if (toGo <= 0) break;
            const std::uint32_t now = pros::millis();
            if (now < judgeFrom) { // getting going: the first window starts when this is over
                windowHeading = theta;
                windowStart = now;
            } else if (FAR_SWEEP_ASSIST && now - windowStart >= static_cast<std::uint32_t>(FAR_SWEEP_WINDOW_MS)) {
                // how fast it turned, counter-clockwise, over the window just ended
                const float dps = lemlib::angleError(windowHeading, theta, false) * 1000.0f / (now - windowStart);
                windowHeading = theta;
                windowStart = now;
                if (dps < FAR_SWEEP_SLOW_DPS) boost = std::min(boost + FAR_SWEEP_BOOST_STEP, 127 - FAR_SWEEP_RIGHT_POWER);
                stuckMs = dps < FAR_SWEEP_STUCK_DPS ? stuckMs + FAR_SWEEP_WINDOW_MS : 0;
                if (stuckMs >= FAR_SWEEP_STUCK_MS && backs < FAR_SWEEP_MAX_BACKS) {
                    // held: straight back FAR_SWEEP_BACK_IN (FAR_SWEEP_BACK_MAX_MS at most), then the turn again
                    const lemlib::Pose from = chassis.getPose();
                    const std::uint32_t backStart = pros::millis();
                    leftMotors.move(-FAR_SWEEP_BACK_POWER);
                    rightMotors.move(-FAR_SWEEP_BACK_POWER);
                    while (pros::millis() - backStart < static_cast<std::uint32_t>(FAR_SWEEP_BACK_MAX_MS) &&
                           !stopAsked() && chassis.getPose().distance(from) < FAR_SWEEP_BACK_IN)
                        pros::delay(10);
                    ++backs;
                    stuckMs = 0;
                    windowHeading = chassis.getPose().theta;
                    windowStart = pros::millis();
                    judgeFrom = windowStart + FAR_SWEEP_SPINUP_MS;
                }
            }
            const int extra = toGo > FAR_SWEEP_EASE_DEG ? boost : 0; // none close to the heading
            topBoost = std::max(topBoost, extra);
            rightMotors.move(FAR_SWEEP_RIGHT_POWER + extra);
            leftMotors.move(FAR_SWEEP_LEFT_POWER - extra);
            pros::delay(10);
        }
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] gets the pin out, curving: turn to %.1f, heading %.1f -> %.1f, moved %.2f in, after %u ms; "
                    "extra power up to %d, backed off %d times\n", runS(),
                    target, startHeading, chassis.getPose().theta, chassis.getPose().distance(startPose),
                    static_cast<unsigned>(pros::millis() - start), topBoost, backs);
    }
    if (stopAsked()) return false;
    settleTurn("back to the tunnel", FAR_OUT_THETA + FAR_BACK_TO_TUNNEL_EXTRA_DEG, FAR_BACK_TO_TUNNEL_TIMEOUT_MS,
               FAR_BACK_TO_TUNNEL_MIN_SPEED);
    if (stopAsked()) return false;
    }
    // (the intake used to start here, before the last drive: against the pin it shoved the robot about 2 in
    // BACKWARD at the start of that drive, every time. It now starts FAR_INTAKE_AFTER_MS into the drive, see below)
    // (2026-11-27, later: the points are now the fourth teaching run's, see FAR_IN_* and FAR_PIN1_*; the moves
    // are the same.)
    // INTO THE TUNNEL, INTAKING: taught on the third teaching run (2026-11-27). The routine stopped right here,
    // after the turn, at (10.08, -2.22) facing 34.2, and the robot was pushed in to where the pin intakes: one
    // mark, (13.46, 0.94) facing 29.3 = FAR_PIN1_*. The hand went 3.3 in straight ahead and then slid about 1.6 in
    // to the right ("it's not necessarily a straight line"), which the robot cannot do. So: the drive in now goes
    // 0.5 in further, as asked (FAR_IN_*), which takes up part of that; from the turn the robot drives slowly
    // along the straight line from where it is to the mark, steering onto it; and it finishes with a small turn
    // to the mark's heading (the earlier recording had the same small left turn at the end: "proofing").
    // What this replaces: one 4.3 in push easing the heading from 33.5 to 14.8 (second teaching run), which ran
    // out of time 3.5 in in, 16 deg past its heading: jammed.
    // (2026-11-27, 17:15: the push is now a plain straight push, FAR_TUNNEL_PUSH_IN forward holding the heading
    // the turn left, measured from where the robot stands, with no steering at a point. The version above steered
    // along a line to an absolute point: its line was 13 deg off the robot's heading, so it swung to 55 deg and
    // back, and it relied on the pose right after a turn, which reads up to 0.75 in off.)
    // the push follows the straight line into mark 2 at FAR_OUT_THETA, steering gently back onto it (the turn
    // was made 0.6 in left of it, see FAR_IN_X), and ends FAR_TUNNEL_PAST_IN past mark 2
    // (the push into the tunnel, lineDrive to just past mark 2, was the first of two goes in and taken out on
    // 2026-11-27: it ended with the sensor at 114 mm, no pin; the last move below is the go that gets it, 27 mm)

    // grab, then turn to FAR_TURN3_THETA (40), still intaking, then stop the intake. (A right-side-only nudge before
    // the grab was tried and taken out.)
    // (Tried and taken out: the early catch during the drive, closing straight after the drive, turning to 35 after
    // the grab, L1's grab at the 0 / 25 deg turn, a timed right-side nudge and a right-side swing before the grab)
    // the grab: close, and intake from here
    const bool l1Grab = FAR_GRAB_TURN && FAR_GRAB_L1;
    std::uint32_t closedAt = pros::millis();
    if (!l1Grab && FAR_LAST_GRAB_OPEN) {
        // (2026-12-06) the claw open for the last move instead of closed: it closes when the sensor sees the pin
        // in (FAR_GOT_PIN_MM) or the drive ends
        subsystems::setClaw(true);
        runlog::print("[auton t=%.1fs] claw open for the last move (sensor %d mm)\n", runS(),
                    static_cast<int>(clawSensor.get_distance()));
    } else if (!l1Grab) {
    grabClose();
    closedAt = pros::millis();
    runlog::print("[auton t=%.1fs] claw closed again, before the last move (sensor %d mm)\n", runS(),
                static_cast<int>(clawSensor.get_distance()));
    }
    if (FAR_STOP_BEFORE_GRAB_DRIVE) { // (2026-12-06) the routine ends here: turned to the tunnel, before its drive in
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        const lemlib::Pose at = chassis.getPose();
        runlog::print("[auton t=%.1fs] STOP before the drive into the tunnel (FAR_STOP_BEFORE_GRAB_DRIVE) at (%.2f, "
                      "%.2f) heading %.1f\n", runS(), at.x, at.y, at.theta);
        return false;
    }
    // (a right-side-only swing back to 40 here, which pulled the robot out between the two goes in, was taken out on
    // 2026-11-27)
    // AFTER THE PIN: one more movement, shown by hand after a full run (2026-11-27, one Y mark, the robot pushed
    // on from where the routine ended): (14.51, 3.36) facing 9.3 = FAR_AFTER_*, "it turns and drives a little".
    // From where the routine ends (about (12.4, 0.7) facing 40) that mark is 3.4 in almost straight ahead, with
    // the robot turned 31 deg left once there. By hand the two happened together; the robot drives the 3.4 in
    // first, holding the heading that points at the mark, and then turns on the spot to 9.3. Turning first and
    // then driving 3.4 in would end 1.7 in to the left of the mark. The intake runs all the way through
    {
        const lemlib::Pose at = chassis.getPose();
        const lemlib::Pose after(FAR_AFTER_X, FAR_AFTER_Y);
        // straight on along the heading the turn back to the tunnel left it at: it is already aimed (a turn to face
        // the point first was taken out, 2026-11-27). The point only sets how far it drives
        const float ahead = at.theta;
        if (l1Grab) {
            // skills' grab (L1's: grabPin, as its pins 1 and 2): claw open and intaking, a drive to the point
            // FAR_GRAB_IN straight ahead, the claw closing as soon as the sensor sees the pin (2026-12-03)
            const float rad = lemlib::degToRad(ahead);
            closedAt = grabPin(at.x + FAR_GRAB_IN * std::sin(rad), at.y + FAR_GRAB_IN * std::cos(rad), ahead,
                               POSE_EXIT_WITHIN_IN, PIN12_CATCH_AFTER_MS, true, TO_PIN_TIMEOUT_MS,
                               PIN12_CATCH_WITHIN_IN);
        } else if (FAR_GRAB_PUSH_ONLY) {
            // (2026-12-06) no drive in: the right-side push below does the grab, with the intake on from its start
            xMotors.move_velocity(subsystems::rpm(100));
            runlog::print("[auton t=%.1fs] no drive in (FAR_GRAB_PUSH_ONLY): right push only\n", runS());
        } else
        easeDrive(FAR_GRAB_TURN ? "goes in" : "drives a little", FAR_GRAB_TURN ? FAR_GRAB_IN : at.distance(after),
                  ahead, ahead - FAR_GRAB_RIGHT_MORE_DEG, FAR_LAST_DRIVE_MAX_MS, FAR_GOT_PIN_MM,
                  FAR_INTAKE_AFTER_MS, FAR_PUSH_RIGHT_ON_STALL);
        if (!l1Grab && FAR_GRAB_END_RIGHT_MS > 0 && !stopAsked()) { // the right side in a bit (FAR_GRAB_END_RIGHT_*)
            const float h0 = chassis.getPose().theta;
            const std::uint32_t pushAt = pros::millis();
            if (FAR_GRAB_END_LEFT_COAST) leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST); // free, as the stick
            leftMotors.brake(); // HOLD, or free to roll with FAR_GRAB_END_LEFT_COAST
            while (pros::millis() - pushAt < static_cast<std::uint32_t>(FAR_GRAB_END_RIGHT_MS) && !stopAsked()) {
                rightMotors.move(FAR_GRAB_END_RIGHT_POWER);
                pros::delay(10);
            }
            leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
            leftMotors.brake();
            rightMotors.brake();
            runlog::print("[auton t=%.1fs] right side in %d ms at %d: heading %.1f -> %.1f, sensor %d mm\n", runS(),
                          FAR_GRAB_END_RIGHT_MS, FAR_GRAB_END_RIGHT_POWER, h0, chassis.getPose().theta,
                          static_cast<int>(clawSensor.get_distance()));
        }
        if (!l1Grab && FAR_LAST_GRAB_OPEN) { // the open-claw grab: close on it now (the intake stops with it)
            grabClose();
            closedAt = pros::millis();
            runlog::print("[auton t=%.1fs] claw closed on the pin (sensor %d mm)\n", runS(),
                        static_cast<int>(clawSensor.get_distance()));
        }
        if (stopAsked()) return false;
        if (FAR_AFTER_LEFT_TURN) settleTurn("turns", FAR_AFTER_THETA, FAR_AFTER_TURN_TIMEOUT_MS);
        if (stopAsked()) return false;
    }
    closedAtOut = closedAt;
    return true;
}

// out of the tunnel, the lift going up. With FAR_OUT_BY_WAYPOINT (2026-12-06): backward in one line to the taught
// waypoint (mark 6), then the intake stopped. Without it, as before: spin to FAR_BACK45_THETA, the intake stopped,
// then straight back. false = stopped
bool backOut(std::uint32_t closedAt) {
    // then back to FAR_BACK45_THETA: the left side forward and the right side backward at FAR_BACK45_POWER (a turn
    // clockwise on the spot), until the heading gets there or FAR_TURN1_TIMEOUT_MS is up. The intake keeps going
    if (FAR_UNSTICK_LIFT_DEG > 0) { // the lift up a little first, so the claw clears whatever it is caught on
        cascade.move_absolute(FAR_UNSTICK_LIFT_DEG, subsystems::rpm(100));
        if (FAR_UNSTICK_LIFT_WAIT_MS > 0) pros::delay(FAR_UNSTICK_LIFT_WAIT_MS);
        runlog::print("[auton t=%.1fs] lift up to %.0f as it turns out (lift at %.0f)\n", runS(), FAR_UNSTICK_LIFT_DEG,
                    cascade.get_position());
    }
    if (FAR_LIFT_ON_TURN_OUT) { // the lift starts up to the scoring height as the turn out starts (2026-12-03)
        cascade.move_absolute(AUTON_LEVEL1_DEG, subsystems::rpm(LIFT_PERCENT));
        runlog::print("[auton t=%.1fs] lift up to %.0f as it turns out, before backing off\n", runS(), AUTON_LEVEL1_DEG);
    }
    if (FAR_OUT_BY_WAYPOINT) {
        // (2026-12-06, evening) the way out as it was shown by hand: backward in one straight line to mark 6
        // (FAR_WAY_*), no spin in the tunnel first. LemLib's moveToPoint turns the robot's back onto the line as it
        // goes. The intake keeps going until the robot is out, as it did through the spin. See FAR_OUT_BY_WAYPOINT
        const lemlib::Pose from = chassis.getPose();
        const std::uint32_t start = pros::millis();
        chassis.moveToPoint(FAR_WAY_X, FAR_WAY_Y, FAR_WAY_TIMEOUT_MS, {.forwards = false, .maxSpeed = FAR_WAY_MAX_SPEED});
        waitMoveWithin(FAR_WAY_X, FAR_WAY_Y, FAR_WAY_EXIT_IN);
        if (stopAsked()) return false;
        if (pros::millis() - closedAt < AUTON_INTAKE_AFTER_GRAB_MS)
            pros::delay(AUTON_INTAKE_AFTER_GRAB_MS - (pros::millis() - closedAt));
        xMotors.brake();
        const lemlib::Pose end = chassis.getPose();
        runlog::print("[auton t=%.1fs] out to the waypoint (%.2f, %.2f), backward from (%.2f, %.2f) heading %.1f: ended "
                    "(%.2f, %.2f) heading %.1f, %.2f in off, after %u ms\n", runS(), FAR_WAY_X, FAR_WAY_Y, from.x, from.y,
                    from.theta, end.x, end.y, end.theta, end.distance(lemlib::Pose(FAR_WAY_X, FAR_WAY_Y)),
                    static_cast<unsigned>(pros::millis() - start));
        if (FAR_STOP_AFTER_BACKOUT) {
            leftMotors.brake(); // HOLD
            rightMotors.brake();
            runlog::print("[auton t=%.1fs] STOP after the back-out (FAR_STOP_AFTER_BACKOUT)\n", runS());
            return false;
        }
        return true;
    }
    if (FAR_BACK45_TURN) {
        const float startHeading = chassis.getPose().theta;
        const std::uint32_t start = pros::millis();
        if (FAR_BACK45_SWING) {
            // LemLib's swing, the left side locked: only the right side drives (backward, turning clockwise), the
            // robot pivoting on its left wheels. Only if it is short of 45 (clockwise), as the spin
            if (lemlib::angleError(FAR_BACK45_THETA, startHeading, false) > 0) {
                chassis.swingToHeading(FAR_BACK45_THETA, lemlib::DriveSide::LEFT, FAR_TURN1_TIMEOUT_MS,
                                       {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
                chassis.waitUntilDone();
            }
        } else {
        leftMotors.move(FAR_BACK45_POWER);
        if (FAR_BACK45_LEFT_ONLY) rightMotors.brake(); // HOLD: pivots on the right wheels
        else rightMotors.move(-FAR_BACK45_POWER);
        while (pros::millis() - start < FAR_TURN1_TIMEOUT_MS && !stopAsked() &&
               lemlib::angleError(FAR_BACK45_THETA, chassis.getPose().theta, false) > 0)
            pros::delay(10);
        }
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] back to %.0f, %s: heading %.1f -> %.1f after %u ms\n", runS(),
                    FAR_BACK45_THETA, FAR_BACK45_SWING ? "swing, left side locked" : "left forward / right back",
                    startHeading, chassis.getPose().theta, static_cast<unsigned>(pros::millis() - start));
    }
    if (stopAsked()) return false;
    if (pros::millis() - closedAt < AUTON_INTAKE_AFTER_GRAB_MS)
        pros::delay(AUTON_INTAKE_AFTER_GRAB_MS - (pros::millis() - closedAt));
    xMotors.brake();

    // then straight back FAR_SCORE2_BACK_IN, turn to face the first goal's point, and score the pin there at alliance
    // level 1, lifting on the way (the same goal as the first score, ending facing FAR_GOAL1_THETA)
    {
        const std::uint32_t backStart = pros::millis();
        if (FAR_BACKOUT_HOLD) {
            // straight back holding a heading (2026-12-03: the moveToPoint back-out drifted from 90.5 to 104.5):
            // FAR_BACK45_THETA if the turn out ran, otherwise the heading it has now. Both sides backward at
            // FAR_BACKOUT_POWER, steered by FAR_BACKOUT_KP per degree off, until it has gone FAR_SCORE2_BACK_IN
            // along that heading or FAR_SCORE2_BACK_TIMEOUT_MS is up; HOLD stops it
            const lemlib::Pose from = chassis.getPose();
            const float hold = FAR_BACK45_TURN ? FAR_BACK45_THETA : from.theta;
            const float rad = lemlib::degToRad(hold);
            while (pros::millis() - backStart < static_cast<std::uint32_t>(FAR_SCORE2_BACK_TIMEOUT_MS) && !stopAsked()) {
                const lemlib::Pose p = chassis.getPose();
                const float back = -((p.x - from.x) * std::sin(rad) + (p.y - from.y) * std::cos(rad));
                if (back >= FAR_SCORE2_BACK_IN) break;
                const float turn = std::clamp(FAR_BACKOUT_KP * lemlib::angleError(hold, p.theta, false),
                                              -FAR_BACKOUT_MAX_TURN, FAR_BACKOUT_MAX_TURN);
                leftMotors.move(-FAR_BACKOUT_POWER + turn); // + turn: clockwise
                rightMotors.move(-FAR_BACKOUT_POWER - turn);
                pros::delay(10);
            }
            leftMotors.brake(); // HOLD
            rightMotors.brake();
        } else
        driveBack(FAR_SCORE2_BACK_IN, FAR_SCORE2_BACK_TIMEOUT_MS, nullptr, 0, FAR_SCORE2_BACK_EXIT_IN);
        const lemlib::Pose end = chassis.getPose();
        runlog::print("[auton t=%.1fs] back %.0f in before the last goal: %u ms, ended (%.2f, %.2f) heading %.1f\n", runS(),
                    FAR_SCORE2_BACK_IN, static_cast<unsigned>(pros::millis() - backStart), end.x, end.y, end.theta);
    }
    if (FAR_STOP_AFTER_BACKOUT) {
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        runlog::print("[auton t=%.1fs] STOP after the back-out (FAR_STOP_AFTER_BACKOUT)\n", runS());
        return false;
    }
    return true;
}

// turn to the goal, drive there lifting to level 1, score the tunnel pin, push while it scores
void scoreTunnelPin(std::uint32_t closedAt) {
    if (stopAsked()) return;
    // the lift starts up now, during the turn, instead of at the start of the drive to the goal
    // (2026-12-03: skills' whole second score here, its fast turn and lifting during the drive, was tried for a
    // moment and taken out: the turn and lift stay as they were, only the score is softer, FAR_SCORE2_SOFT)
    if (FAR_LIFT_AFTER_DRIVE_STARTS_MS <= 0) cascade.move_absolute(AUTON_LEVEL1_DEG, subsystems::rpm(LIFT_PERCENT));
    // (2026-12-06, evening) the cup goes to mark 7's point (FAR_SCORE3_*), square on the goal, and the drive there
    // starts straight from the back-out with no turn on the spot first (the drive curves round itself; FAR_SCORE3_ON).
    // Otherwise the point of 2026-12-03 (FAR_SCORE2_*) and the turn to face it, as before
    const float goalX = FAR_SCORE3_ON ? FAR_SCORE3_X : FAR_SCORE2_X;
    const float goalY = FAR_SCORE3_ON ? FAR_SCORE3_Y : FAR_SCORE2_Y;
    const float goalTheta = FAR_SCORE3_ON ? FAR_SCORE3_THETA : FAR_SCORE2_THETA;
    if (!FAR_SCORE3_ON) {
        const lemlib::Pose at = chassis.getPose();
        settleTurn("to the goal", lemlib::radToDeg(std::atan2(goalX - at.x, goalY - at.y)), FAR_TURN1_TIMEOUT_MS,
                   FAR_GOAL_TURN_MIN_SPEED, FAR_GOAL_TURN_EXIT_DEG);
    }
    if (stopAsked()) return;
    scoreSoft = FAR_SCORE2_SOFT;
    scoreStallWithinIn = FAR_SCORE2_STALL_WITHIN_IN; // (2026-12-06) a stall, or the drive's end, far out is not the goal
    // (2026-12-06, "before scoring just start driving forward at 127 min speed") the drive to the goal at
    // FAR_SCORE2_MIN_SPEED at least (0 = LemLib's own slow-down, as before)
    bool scoring = true;
    if (FAR_SCORE2_DRIVE_IN_FIRST_MS > 0) {
        // (2026-12-07, "do a similar drive in for scoring the last pin, like the preload") the drive to the goal
        // scores nothing on the way: on the goal it drives in FAR_SCORE2_DRIVE_IN_FIRST_MS, then the lift comes down.
        // The lift goes up FAR_LIFT_AFTER_DRIVE_STARTS_MS into the drive, as before
        while (macros::isRunning(macros::Macro::ResetAll) && !stopAsked()) pros::delay(10);
        const float lead = FAR_SCORE3_ON ? FAR_SCORE3_LEAD : 0.6f;
        chassis.moveToPose(goalX, goalY, goalTheta, FAR_SCORE3_ON ? TO_FAR_SCORE3_TIMEOUT_MS : TO_FAR_GOAL1_TIMEOUT_MS,
                           {.forwards = true, .lead = lead, .minSpeed = FAR_SCORE2_MIN_SPEED});
        const std::uint32_t driveStart = pros::millis();
        bool lifted = false;
        scoring = driveInThenScore("first pin", goalTheta, FAR_SCORE2_DRIVE_IN_FIRST_MS, [&] {
            if (lifted || pros::millis() - driveStart < static_cast<std::uint32_t>(FAR_LIFT_AFTER_DRIVE_STARTS_MS))
                return;
            lifted = true;
            cascade.move_absolute(AUTON_LEVEL1_DEG, subsystems::rpm(LIFT_PERCENT));
            runlog::print("[auton t=%.1fs] lift up to %.0f, %d ms into the drive\n", runS(), AUTON_LEVEL1_DEG,
                          FAR_LIFT_AFTER_DRIVE_STARTS_MS);
        }, goalX, goalY, FAR_SCORE2_STALL_WITHIN_IN);
    } else {
    liftDriveLiftDelayMs = FAR_LIFT_AFTER_DRIVE_STARTS_MS; // (2026-12-06) the lift waits until the drive is under way
    liftDrive(AUTON_LEVEL1_DEG, goalX, goalY, goalTheta,
              FAR_SCORE3_ON ? TO_FAR_SCORE3_TIMEOUT_MS : TO_FAR_GOAL1_TIMEOUT_MS,
              closedAt, 127, LIFT_PERCENT, POSE_EXIT_WITHIN_IN, macros::NO_PLACE_FLOOR, SCORE_EARLY_IN, 0, 0,
              FAR_SCORE3_ON ? FAR_SCORE3_LEAD : 0.6f, 0, 127, false, FAR_SCORE2_MIN_SPEED);
    liftDriveLiftDelayMs = 0;
    }
    scoreStallWithinIn = 0;
    if (scoring) farPushWhileScoring("first pin", goalTheta);
    scoreSoft = false;
    finishScore();
}

} // namespace

void farSide() {
    fastBackups = false;
    struct PinInWatchScope { // FAR_STOP_INTAKE_WHEN_IN: on for this run only, off however it ends
        PinInWatchScope() { pinInWatchOn = true; }
        ~PinInWatchScope() { pinInWatchOn = false; }
    } pinInWatchScope;
    // twice: the odometry task can write over a setPose that lands in the middle of its update (umbmark.cpp)
    chassis.setPose(0, 0, 0);
    pros::delay(20);
    chassis.setPose(0, 0, 0);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD); // driver control sets it back to COAST when it starts

    if (!wiggleAndPreload()) return;
    if (!toTheTunnel()) return;
    std::uint32_t closedAt = 0;
    if (!intoTheTunnel(closedAt)) return;
    if (!backOut(closedAt)) return;
    scoreTunnelPin(closedAt);

    // rest of the routine goes here
}
