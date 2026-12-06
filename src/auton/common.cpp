// Definitions for common.hpp (what each one does is written there)
#include "common.hpp"
#include "autons.hpp"
#include "runlog.hpp"

namespace auton {

bool testRun = false;
bool testStopped = false;
bool testYBefore = true;
int teachStopAfterTurn = 0;
bool teachRun = false;
int teachTurns = 0;

void grabClose() {
    subsystems::setClaw(false);
    if (AUTON_INTAKE_AFTER_GRAB_MS == 0) xMotors.brake();
}
std::uint32_t runStartMs = 0;

float runS() { return (pros::millis() - runStartMs) / 1000.0f; }
bool rollersWatchOn = false;
std::uint32_t rollersHeldSince = 0;

void rollersWatch() {
    if (!rollersWatchOn) return;
    const std::int32_t told = xMotors.get_target_velocity(); // (a motor that does not answer reads a huge number)
    if (subsystems::clawOpen() || told <= 0 || told > 1000) { // a grab under way, or stopped already
        rollersHeldSince = 0;
        return;
    }
    if (rollersHeldSince == 0) rollersHeldSince = pros::millis();
    const double lift = cascade.get_position();
    const bool high = ROLLERS_STOP_ABOVE_DEG > 0 && lift >= ROLLERS_STOP_ABOVE_DEG;
    if (!high && pros::millis() - rollersHeldSince < AUTON_INTAKE_AFTER_GRAB_MS) return;
    const std::vector<double> was = xMotors.get_actual_velocity_all();
    xMotors.brake();
    runlog::print("[auton t=%.1fs] rollers stopped %lu ms after the claw closed (%s, lift at %.0f); they were turning at "
                "%.0f and %.0f rpm\n", runS(), static_cast<unsigned long>(pros::millis() - rollersHeldSince),
                high ? "the pin is up high" : "time", lift, was.size() > 0 ? was[0] : 0.0,
                was.size() > 1 ? was[1] : 0.0);
    rollersHeldSince = 0;
}

bool stopAsked() {
    rollersWatch();
    pinInWatch(); // (the claw's rollers after a grab, above: here because every wait loop comes through here)
    if (!testRun) return false;
    if (testStopped) return true;
    const bool y = master.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
    const bool pressed = y && !testYBefore;
    testYBefore = y;
    if (!pressed) return false;
    testStopped = true;
    chassis.cancelMotion(); // the move in progress ends; HOLD stops the drive
    leftMotors.brake();
    rightMotors.brake();
    xMotors.brake();
    const lemlib::Pose at = chassis.getPose();
    runlog::print("[auton] STOPPED by Y at (%.2f, %.2f) heading %.1f. Push it by hand from here, a tap of Y at each key "
                "step\n", at.x, at.y, at.theta);
    master.rumble("..");
    return true;
}

void waitMove() {
    while (chassis.isInMotion()) {
        if (stopAsked()) break;
        pros::delay(10);
    }
    chassis.waitUntilDone();
}
bool pinInWatchOn = false;

void pinInWatch() {
    if (!pinInWatchOn || !FAR_STOP_INTAKE_WHEN_IN || subsystems::clawOpen()) return;
    const std::int32_t told = xMotors.get_target_velocity(); // (a motor that does not answer reads a huge number)
    if (told <= 0 || told > 1000) return; // not intaking
    const std::int32_t mm = clawSensor.get_distance();
    if (mm <= 0 || mm > FAR_GOT_PIN_MM) return;
    xMotors.brake();
    runlog::print("[auton t=%.1fs] pin in (sensor %d mm): intake stopped\n", runS(), static_cast<int>(mm));
}
bool goal2Score = false;
double scoreFloorDeg = macros::NO_PLACE_FLOOR;
double scoreLandBelowDeg = macros::NO_LAND_BELOW;
bool scoreClassic = false;
bool scoreSoft = false;
bool scoreNoOuttake = false;
bool scoreDownAfterLetGo = false;

void waitPose(float x, float y, float theta, float exitWithin, const std::function<void()>& eachTick) {
    const std::uint32_t start = pros::millis();
    const lemlib::Pose target(x, y);
    const char* why = "LemLib ended it (its own exit or the timeout)";
    int smallMs = 0, largeMs = 0;
    while (chassis.isInMotion()) {
        if (stopAsked()) break; // Y in a test run
        const lemlib::Pose pose = chassis.getPose();
        const float dist = pose.distance(target);
        const bool headingOk =
            std::isnan(theta) || std::fabs(std::remainder(pose.theta - theta, 360.0)) <= ARRIVED_HEADING_DEG;
        smallMs = dist <= ARRIVED_SMALL_IN && headingOk ? smallMs + 10 : 0;
        largeMs = dist <= ARRIVED_LARGE_IN && headingOk ? largeMs + 10 : 0;
        if (exitWithin > 0 && dist <= exitWithin) why = "within the early exit range";
        else if (smallMs >= ARRIVED_SMALL_MS) why = "arrived (small range)";
        else if (largeMs >= ARRIVED_LARGE_MS) why = "arrived (large range)";
        else {
            if (eachTick) eachTick();
            pros::delay(10);
            continue;
        }
        chassis.cancelMotion(); // HOLD stops it here
        break;
    }
    chassis.waitUntilDone();
    const lemlib::Pose end = chassis.getPose();
    runlog::print("[auton t=%.1fs] to (%.1f, %.1f, %.0f): %lu ms, %s; ended %.2f in off at (%.1f, %.1f), heading %.1f deg off\n", runS(), x,
                y, theta, static_cast<unsigned long>(pros::millis() - start), why, end.distance(target), end.x,
                end.y, std::remainder(end.theta - theta, 360.0));
}

void finishScore(bool waitOuttake) {
    while (macros::isBusy() && (waitOuttake || !subsystems::clawOpen()) && !stopAsked()) pros::delay(10);
    if (!waitOuttake && subsystems::clawOpen() && !stopAsked()) pros::delay(SCORE_CLAW_OPEN_WAIT_MS);
}

void startScore() {
    if (rollersWatchOn) { // (2026-12-06) what both rollers are doing as the score starts: is one still turning?
        const std::vector<double> was = xMotors.get_actual_velocity_all();
        runlog::print("[auton t=%.1fs] score starts: rollers told %d rpm, turning at %.0f and %.0f rpm, lift at %.0f\n",
                    runS(), static_cast<int>(xMotors.get_target_velocity()), was.size() > 0 ? was[0] : 0.0,
                    was.size() > 1 ? was[1] : 0.0, cascade.get_position());
    }
    xMotors.brake();
    // the lift goes down at this speed in the auton, the same as driver control's R1 (2026-11-29; 100 was used before)
    macros::setPlaceDownPercent(goal2Score ? GOAL2_PLACE_DOWN_PCT : scoreSoft ? SOFT_PLACE_DOWN_PCT : AUTON_PLACE_DOWN_PCT);
    // (2026-11-30) no outtake on any score now: tried in driver control, it did nothing. The preload and pin 5
    // (scoreNoOuttake) keep the 0.3 s wait after letting go; every other score ends as soon as the claw opens
    // (SCORE_AFTER_MS), so the robot backs off at once. (Before: 100%, 40% for scoreSoft, 0.3 s each.)
    // SOFT_PLACE_OUTTAKE_PCT is kept for if it comes back
    (void)SOFT_PLACE_OUTTAKE_PCT;
    macros::setPlaceOuttakePercent(0);
    macros::setPlaceAfterMs(scoreNoOuttake ? NO_OUTTAKE_WAIT_MS : SCORE_AFTER_MS);
    macros::setPlaceDownAfterLetGo(scoreDownAfterLetGo);
    macros::setPlaceFloorDeg(scoreFloorDeg);
    macros::setPlaceLandBelowDeg(scoreLandBelowDeg);
    macros::setPlaceClassic(scoreClassic);
    macros::request(macros::Macro::PlaceRelease, true);
}
bool scoreSquareUp = false;
float scoreStallWithinIn = 0;
int liftDriveLiftDelayMs = 0;

void waitPoseThenScore(float x, float y, float theta, const std::function<void()>& eachTick,
                       float exitWithin, float earlyIn, int stallWaitMs,
                       float pushOnIn, bool stallEndsDrive) {
    const lemlib::Pose goal(x, y);
    bool started = false;
    bool driveStalled = false; // stallEndsDrive: a stall ended the drive, the push on comes next
    const std::uint32_t driveStart = pros::millis();
    int stillMs = 0;
    bool stallIgnoredSaid = false; // the "not the goal" line is printed once a score (scoreStallWithinIn)
    // where the robot was each 10 ms over the last SCORE_STUCK_WINDOW_MS, for the "not getting anywhere" stall check
    constexpr int STUCK_SLOTS = SCORE_STUCK_WINDOW_MS / 10;
    float stuckX[STUCK_SLOTS] = {}, stuckY[STUCK_SLOTS] = {};
    int stuckSlot = 0, stuckFilled = 0;
    waitPose(x, y, theta, exitWithin, [&] {
        // the scoring motion opened the claw: the pin is on, end the drive. Against a goal the robot can stop short
        // of its point (3.8 in at the fifth goal) and used to push there until the timeout, a second each time
        // (2026-11-25)
        if (started && subsystems::clawOpen()) {
            chassis.cancelMotion();
            return;
        }
        if (started || driveStalled) return;
        if (earlyIn > 0 && chassis.getPose().distance(goal) <= earlyIn) {
            startScore();
            started = true;
            runlog::print("[auton t=%.1fs] scoring started %.1f in from the goal\n", runS(), chassis.getPose().distance(goal));
            return;
        }
        const bool still = std::fabs(leftMotors.get_actual_velocity()) < SCORE_STALL_RPM &&
                           std::fabs(rightMotors.get_actual_velocity()) < SCORE_STALL_RPM;
        // (2026-12-06) a stall far from the point does not count for this score (scoreStallWithinIn, above); said
        // once in the log, so a run that hung at the start shows it
        const bool stallCounts = scoreStallWithinIn <= 0 || chassis.getPose().distance(goal) <= scoreStallWithinIn;
        if (still && !stallCounts && !stallIgnoredSaid && pros::millis() - driveStart >= SCORE_STALL_IGNORE_MS) {
            stallIgnoredSaid = true;
            runlog::print("[auton t=%.1fs] slow %.1f in from the goal at (%.1f, %.1f) heading %.1f, %lu ms in: not the "
                        "goal (over %.0f in out), driving on\n", runS(), chassis.getPose().distance(goal),
                        chassis.getPose().x, chassis.getPose().y, std::remainder(chassis.getPose().theta, 360.0f),
                        static_cast<unsigned long>(pros::millis() - driveStart), scoreStallWithinIn);
        }
        stillMs = still && stallCounts && pros::millis() - driveStart >= SCORE_STALL_IGNORE_MS ? stillMs + 10 : 0;
        // also a stall: the robot has moved under SCORE_STUCK_MOVE_IN in the last SCORE_STUCK_WINDOW_MS, even if a
        // side is still turning (2026-11-30: pin 8 pushed against goal 2 with one side slipping, and the check on both
        // sides' speed never fired: it ran the drive's whole 2.5 s time limit)
        const lemlib::Pose now = chassis.getPose();
        const lemlib::Pose then(stuckX[stuckSlot], stuckY[stuckSlot]);
        stuckX[stuckSlot] = now.x;
        stuckY[stuckSlot] = now.y;
        stuckSlot = (stuckSlot + 1) % STUCK_SLOTS;
        if (stuckFilled < STUCK_SLOTS) stuckFilled++;
        // (only within SCORE_STUCK_WITHIN_IN of the point: pin 2's score once started way too early, probably here,
        // with the robot slow to get going after its turn, 2026-11-30)
        const bool stuck = stuckFilled == STUCK_SLOTS && pros::millis() - driveStart >= SCORE_STALL_IGNORE_MS &&
                           now.distance(then) < SCORE_STUCK_MOVE_IN && now.distance(goal) <= SCORE_STUCK_WITHIN_IN &&
                           stallCounts; // (2026-12-06) and inside scoreStallWithinIn when that is set
        if (stillMs >= SCORE_STALL_MS || stuck) {
            // stallEndsDrive (goal 2, 2026-12-01): a stall here only ends the drive; the push on (pushOnIn) always
            // follows and scores on its own stall, against the goal itself. The robot slowing to a stop at the point
            // counted as a stall and scored there: pins 7 and 8 stopped where the odometry put the goal (-34.7 and
            // -33.9 in x, as pins 5 and 6) but short of it, the odometry having drifted by then, and missed
            if (stallEndsDrive) {
                driveStalled = true;
                runlog::print("[auton t=%.1fs] stalled %.1f in from the goal at (%.1f, %.1f) heading %.1f, %lu ms in: "
                            "pushing on\n", runS(), chassis.getPose().distance(goal), chassis.getPose().x,
                            chassis.getPose().y, std::remainder(chassis.getPose().theta, 360.0f),
                            static_cast<unsigned long>(pros::millis() - driveStart));
                chassis.cancelMotion();
                return;
            }
            if (stallWaitMs > 0) pros::delay(stallWaitMs); // the drive keeps pushing meanwhile
            if (scoreSquareUp && !std::isnan(theta)) {
                // (2026-12-03, pin 1's score) stalled on the goal ~11 in short of the point, still ~5 deg off: LemLib
                // turns to the final heading only inside its last 7.5 in, so it never straightened and the left side
                // wasn't in. Keep pushing and turn to theta (the lagging side drives in), then score still pushing
                chassis.cancelMotion();
                chassis.waitUntilDone();
                const float before = chassis.getPose().theta;
                const std::uint32_t sqStart = pros::millis();
                while (pros::millis() - sqStart < SQUARE_UP_MAX_MS && !stopAsked()) {
                    const float off = lemlib::angleError(theta, chassis.getPose().theta, false); // + = clockwise
                    if (std::fabs(off) <= SQUARE_UP_DEG) break;
                    const int turn = static_cast<int>(std::clamp(off * SQUARE_UP_KP, -SQUARE_UP_MAX_TURN, SQUARE_UP_MAX_TURN));
                    leftMotors.move(SQUARE_UP_PUSH + turn);
                    rightMotors.move(SQUARE_UP_PUSH - turn);
                    pros::delay(10);
                }
                runlog::print("[auton t=%.1fs] squared up on the goal: heading %.1f -> %.1f (want %.0f) in %lu ms\n",
                            runS(), before, chassis.getPose().theta, theta,
                            static_cast<unsigned long>(pros::millis() - sqStart));
                leftMotors.move(SQUARE_UP_PUSH);
                rightMotors.move(SQUARE_UP_PUSH);
                startScore();
                started = true;
                const std::uint32_t pushStart = pros::millis();
                while (!subsystems::clawOpen() && pros::millis() - pushStart < SQUARE_UP_PUSH_MAX_MS && !stopAsked())
                    pros::delay(10);
                leftMotors.brake();
                rightMotors.brake();
                runlog::print("[auton t=%.1fs] scoring started %.1f in from the goal: stalled at (%.1f, %.1f), squared up\n",
                            runS(), chassis.getPose().distance(goal), chassis.getPose().x, chassis.getPose().y);
                return;
            }
            startScore();
            started = true;
            runlog::print("[auton t=%.1fs] scoring started %.1f in from the goal: stalled at (%.1f, %.1f) heading %.1f, %lu "
                        "ms in\n", runS(), chassis.getPose().distance(goal), chassis.getPose().x, chassis.getPose().y,
                        std::remainder(chassis.getPose().theta, 360.0f),
                        static_cast<unsigned long>(pros::millis() - driveStart));
            return;
        }
        if (eachTick) eachTick();
    });
    if (!started && pushOnIn > 0 && !stopAsked()) {
        // got to the point without a stall: on straight ahead until one, pushOnIn at most
        const lemlib::Pose from = chassis.getPose();
        const float h = lemlib::degToRad(from.theta);
        chassis.moveToPoint(from.x + pushOnIn * std::sin(h), from.y + pushOnIn * std::cos(h), PUSH_ON_TIMEOUT_MS,
                            {.forwards = true});
        const std::uint32_t pushStart = pros::millis();
        int still = 0;
        while (chassis.isInMotion()) {
            if (stopAsked()) break;
            if (started) {
                if (subsystems::clawOpen()) { chassis.cancelMotion(); break; } // the pin is on
            } else {
                const bool slow = std::fabs(leftMotors.get_actual_velocity()) < SCORE_STALL_RPM &&
                                  std::fabs(rightMotors.get_actual_velocity()) < SCORE_STALL_RPM;
                still = slow && pros::millis() - pushStart >= PUSH_ON_STALL_IGNORE_MS ? still + 10 : 0;
                if (still >= SCORE_STALL_MS) {
                    if (stallWaitMs > 0) pros::delay(stallWaitMs); // the drive keeps pushing meanwhile
                    startScore();
                    started = true;
                    runlog::print("[auton t=%.1fs] scoring started after pushing on %.1f in: stalled at (%.1f, %.1f) "
                                "heading %.1f\n", runS(), chassis.getPose().distance(from), chassis.getPose().x,
                                chassis.getPose().y, std::remainder(chassis.getPose().theta, 360.0f));
                }
            }
            pros::delay(10);
        }
        chassis.waitUntilDone();
        if (!started)
            runlog::print("[auton t=%.1fs] pushed on %.1f in without a stall: scoring there\n", runS(),
                        chassis.getPose().distance(from));
    }
    if (!started && !stopAsked()) { // not after a Y stop in a test run
        // (2026-12-06) with scoreStallWithinIn set, a drive that ran out of time far from its point does not score
        // there either: the pin stays in the claw and the routine carries on (the place is judged by the odometry,
        // not by how long it has been: the robot frees itself from the wall, but when it does cannot be told)
        if (scoreStallWithinIn > 0 && chassis.getPose().distance(goal) > scoreStallWithinIn)
            runlog::print("[auton t=%.1fs] the drive ended %.1f in from the goal at (%.1f, %.1f) heading %.1f: not "
                        "scoring there (over %.0f in out), the pin stays in the claw\n", runS(),
                        chassis.getPose().distance(goal), chassis.getPose().x, chassis.getPose().y,
                        std::remainder(chassis.getPose().theta, 360.0f), scoreStallWithinIn);
        else startScore();
    }
}
bool fastBackups = false;
lemlib::Pose lastBackTarget(0, 0, 0), back3Target(0, 0, 0);

void driveBack(float inches, int timeoutMs, const std::function<void()>& once, float onceAfterIn,
               float exitWithin, float minSpeed,
               const lemlib::Pose* to) {
    const lemlib::Pose now = chassis.getPose();
    const float heading = lemlib::degToRad(now.theta);
    const lemlib::Pose target = to != nullptr ? lemlib::Pose(to->x, to->y)
                                              : lemlib::Pose(now.x - inches * std::sin(heading),
                                                             now.y - inches * std::cos(heading));
    lastBackTarget = target;
    // back-ups of BACK_FAST_FROM_IN or more keep up at least BACK_MIN_SPEED to the end instead of slowing to a stop
    // (LemLib's minSpeed), and the motors coast as it ends, so what comes next starts with the robot still rolling
    // (2026-11-30). Short ones (pin 5's 1 in back-off) stop as before
    const bool fast = fastBackups && inches >= BACK_FAST_FROM_IN;
    if (fast) {
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
        chassis.moveToPoint(target.x, target.y, timeoutMs,
                            {.forwards = false, .minSpeed = minSpeed, .earlyExitRange = exitWithin});
    } else {
        chassis.moveToPoint(target.x, target.y, timeoutMs, {.forwards = false});
    }
    bool done = once == nullptr;
    while (chassis.isInMotion() && chassis.getPose().distance(target) > exitWithin) {
        if (stopAsked()) break; // Y in a test run
        if (!done && chassis.getPose().distance(now) >= onceAfterIn) {
            once();
            done = true;
        }
        pros::delay(10);
    }
    if (!done && !stopAsked()) once();
    chassis.cancelMotion(); // (nothing to cancel if it already ended) HOLD stops it here
    chassis.waitUntilDone();
    if (fast) chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
}
PinCatch lastCatch;

std::uint32_t grabPin(float x, float y, float theta, float exitWithin,
                      std::uint32_t catchAfterMs, bool stopOnCatch, int timeoutMs,
                      float catchWithinIn, float lead) {
    // finishScore() returns before its outtake is over, and the outtake ends by stopping motors 14/16: let it finish
    // first, or it would stop the intake started below (normally already over by the end of the drive back).
    // Other macros (B's reset) don't touch motors 14/16 and the claw, so the grab doesn't wait for them
    while (macros::isRunning(macros::Macro::PlaceRelease)) pros::delay(10);
    subsystems::setClaw(true);
    const std::uint32_t openedAt = pros::millis();
    xMotors.move_velocity(subsystems::rpm(100));
    bool caught = false;
    std::uint32_t closedAt = 0;
    auto sees = [] {
        const std::int32_t mm = clawSensor.get_distance();
        return mm > 0 && mm <= subsystems::CLAW_CATCH_MM;
    };
    // the early catch: closes the claw the moment it sees the pin (and ends the drive, with stopOnCatch)
    const lemlib::Pose pinPoint(x, y);
    lastCatch.valid = false;
    float caughtAtIn = -1; // how far from the point the early catch closed the claw
    auto watch = [&] {
        if (catchAfterMs == 0 || caught || pros::millis() - openedAt < catchAfterMs) return;
        const float away = chassis.getPose().distance(pinPoint);
        if (catchWithinIn > 0 && away > catchWithinIn) return;
        if (!sees()) return;
        if (catchWithinIn > 0 && clawSensor.get_distance() < PIN12_CATCH_MIN_MM) return; // pins 1 and 2: not a pin
        caught = true;
        caughtAtIn = away;
        lastCatch = {true, chassis.getPose(), static_cast<int>(clawSensor.get_distance())};
        grabClose();
        closedAt = pros::millis();
        if (stopOnCatch) chassis.cancelMotion();
    };
    auto stopped = [&] { return caught && stopOnCatch; };

    const bool anyHeading = std::isnan(theta);
    auto drive = [&](int timeoutMs, float maxSpeed) {
        if (anyHeading) chassis.moveToPoint(x, y, timeoutMs, {.forwards = true, .maxSpeed = maxSpeed});
        else chassis.moveToPose(x, y, theta, timeoutMs, {.forwards = true, .lead = lead, .maxSpeed = maxSpeed});
    };
    drive(timeoutMs, 127);
    // LemLib can't change a move's speed part way, so the first move is cancelled and a slow one started
    const lemlib::Pose pin(x, y);
    while (chassis.isInMotion() && chassis.getPose().distance(pin) > PIN_SLOW_WITHIN_IN) {
        watch();
        pros::delay(10);
    }
    if (chassis.isInMotion() && !stopped()) {
        // a cancelled move sets the drive to 0 for ~10 ms before the next starts: coast through that
        // instead of HOLD braking hard at speed
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
        chassis.cancelMotion();
        chassis.waitUntilDone(); // the first move has fully ended, so the next isn't dropped
        drive(PIN_SLOW_TIMEOUT_MS, PIN_SLOW_SPEED);
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    }
    if (!stopped()) waitPose(x, y, theta, exitWithin, watch);
    chassis.waitUntilDone();

    int waited = 0;
    for (; !caught && waited < PIN_CATCH_WAIT_MS; waited += 10) {
        if (sees() && pros::millis() - openedAt >= catchAfterMs) break;
        pros::delay(10);
    }
    if (!caught) {
        if (waited < PIN_CATCH_WAIT_MS) lastCatch = {true, chassis.getPose(), static_cast<int>(clawSensor.get_distance())};
        grabClose();
        closedAt = pros::millis();
    }
    runlog::print("[auton t=%.1fs] pin (%.1f, %.1f): claw closed (%s, sensor %d mm, %.1f in from the point; early "
                "catch %.1f in out)\n", runS(), x, y, caught ? "caught on the way" : waited < PIN_CATCH_WAIT_MS ? "caught" : "timed out",
                static_cast<int>(clawSensor.get_distance()), chassis.getPose().distance(pin), caughtAtIn);
    if (!anyHeading) { // (2026-12-06, pin 1 "is off and picked up at an angle": the line above has no heading)
        const lemlib::Pose at = lastCatch.valid ? lastCatch.pose : chassis.getPose();
        const float tRad = lemlib::degToRad(theta);
        runlog::print("[auton t=%.1fs] pin (%.1f, %.1f): robot at (%.1f, %.1f) heading %.1f when the claw closed (wanted "
                    "%.1f), %.1f in to the right of its line in, %.1f in short of the point\n", runS(), x, y, at.x, at.y,
                    std::remainder(at.theta, 360.0f), theta,
                    (at.x - x) * std::cos(tRad) - (at.y - y) * std::sin(tRad),
                    -((at.x - x) * std::sin(tRad) + (at.y - y) * std::cos(tRad)));
    }
    return closedAt;
}

void liftDrive(double liftDeg, float x, float y, float theta, int timeoutMs, std::uint32_t closedAt,
               float maxSpeed, int liftPercent, float exitWithin,
               double placeFloorDeg, float earlyIn, int stallWaitMs,
               float pushOnIn, float lead, float slowWithinIn, float slowSpeed,
               bool stallEndsDrive, float minSpeed) {
    scoreFloorDeg = placeFloorDeg;
    // B's reset must be over before lifting, or the two fight over the lift (normally long over by now)
    while (macros::isRunning(macros::Macro::ResetAll)) pros::delay(10);
    const std::uint32_t driveStart = pros::millis();
    bool lifted = liftDriveLiftDelayMs <= 0;
    if (lifted) cascade.move_absolute(liftDeg, subsystems::rpm(liftPercent));
    // (liftDriveLiftDelayMs) the lift up once the drive has been going that long, checked every 10 ms below
    auto liftWhenDue = [&] {
        if (lifted || pros::millis() - driveStart < static_cast<std::uint32_t>(liftDriveLiftDelayMs)) return;
        lifted = true;
        cascade.move_absolute(liftDeg, subsystems::rpm(liftPercent));
        runlog::print("[auton t=%.1fs] lift up to %.0f, %d ms into the drive\n", runS(), liftDeg, liftDriveLiftDelayMs);
    };
    // theta NAN: a plain drive to the point (moveToPoint), no final heading to curve round to (goal 2, 2026-11-30)
    if (std::isnan(theta)) chassis.moveToPoint(x, y, timeoutMs, {.forwards = true, .maxSpeed = maxSpeed});
    else chassis.moveToPose(x, y, theta, timeoutMs,
                            {.forwards = true, .lead = lead, .maxSpeed = maxSpeed, .minSpeed = minSpeed});
    // slowWithinIn > 0: once that close to the point, the same drive again at slowSpeed (LemLib can't change a drive's
    // speed part way: cancelled and started again, coasting through the ~10 ms between) (pin 4, 2026-11-30)
    if (slowWithinIn > 0) {
        const lemlib::Pose goal(x, y);
        // (2026-12-06) the goal met BEFORE the slow-down point: this loop had no stall check, so the robot sat pushing
        // on the goal for the drive's whole time limit and only then scored. Pin 3 met its goal 8.7 in out (the slow
        // zone is the last 8) and waited 3.5 s: "the robot kinda hesitates before scoring". Both sides under
        // SCORE_STALL_RPM for SCORE_STALL_MS, as everywhere, but only within LIFT_DRIVE_STALL_WITHIN_IN of the point
        // (the drive starts 16 in out, from a stop). It then goes on as if the slow-down point had been reached: the
        // slow drive and its own stall check, which scores about 0.4 s later
        const std::uint32_t fastStart = pros::millis();
        int fastStillMs = 0;
        while (chassis.isInMotion() && chassis.getPose().distance(goal) > slowWithinIn && !stopAsked()) {
            if (pros::millis() - closedAt >= AUTON_INTAKE_AFTER_GRAB_MS) xMotors.brake();
            const bool still = std::fabs(leftMotors.get_actual_velocity()) < SCORE_STALL_RPM &&
                               std::fabs(rightMotors.get_actual_velocity()) < SCORE_STALL_RPM;
            const bool near = chassis.getPose().distance(goal) <= LIFT_DRIVE_STALL_WITHIN_IN;
            fastStillMs = still && near && pros::millis() - fastStart >= SCORE_STALL_IGNORE_MS ? fastStillMs + 10 : 0;
            if (fastStillMs >= SCORE_STALL_MS) {
                runlog::print("[auton t=%.1fs] met the goal %.1f in out, before the slow-down point (%.0f in), at (%.1f, "
                            "%.1f) heading %.1f: not waiting out the drive\n", runS(), chassis.getPose().distance(goal),
                            slowWithinIn, chassis.getPose().x, chassis.getPose().y,
                            std::remainder(chassis.getPose().theta, 360.0f));
                break;
            }
            pros::delay(10);
        }
        if (chassis.isInMotion() && !stopAsked()) {
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
            chassis.cancelMotion();
            chassis.waitUntilDone();
            if (std::isnan(theta)) chassis.moveToPoint(x, y, timeoutMs, {.forwards = true, .maxSpeed = slowSpeed});
            else chassis.moveToPose(x, y, theta, timeoutMs, {.forwards = true, .lead = lead, .maxSpeed = slowSpeed});
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        }
    }
    waitPoseThenScore(x, y, theta, [closedAt, &liftWhenDue] {
        liftWhenDue();
        if (pros::millis() - closedAt >= AUTON_INTAKE_AFTER_GRAB_MS) xMotors.brake();
    }, exitWithin, earlyIn, stallWaitMs, pushOnIn, stallEndsDrive);
    scoreFloorDeg = macros::NO_PLACE_FLOOR; // (startScore has already passed it on)
    // (if scoring started before the 2 s were up, startScore() stopped the intake: the outtake comes next anyway)
}

} // namespace auton

// The test-run API in autons.hpp (controls.cpp and simpleSkills.cpp call these)
using namespace auton;

void setTestRun(bool on) {
    testRun = on;
    if (on) {
        testStopped = false;
        testYBefore = true;
    }
}
bool testRunWasStopped() { return testStopped; }
void setTeachRun(int stopAfterTurn) {
    teachStopAfterTurn = stopAfterTurn;
    teachRun = stopAfterTurn > 0;
    teachTurns = 0;
}

// simpleSkills (src/simpleSkills.cpp) checks Y in a test run through this
bool autonStopAsked() { return stopAsked(); }
