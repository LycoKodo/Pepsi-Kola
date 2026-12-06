#include <algorithm>
#include <cmath>
#include <functional>
#include "main.h"
#include "autons.hpp"
#include "macros.hpp"
#include "robot-config.hpp"
#include "subsystems.hpp"

// Autonomous routines. Each one is a plain blocking function; runAuton() (src/main.cpp) picks one by the
// selector's number. Set the alliance on the selector's Qual tab before the match: routines read it

// --- closeSide numbers -------------------------------------------------------------------------------
// Inches and degrees; the robot starts at 0, 0 facing 0 deg (= +y), clockwise positive
// STOP BUTTON FOR TEST RUNS (2026-11-27). While a routine is run as a test (hold A, press B or X; controls.cpp
// calls setTestRun), pressing Y stops it at once, wherever it is: the move in progress is cancelled, the drive
// holds, and the routine returns at its next check. Driver control then lets the drive coast, so the robot can be
// pushed by hand from there, and records the path. Never in a match: autonomous() does not set this.
// (Before this, three versions of a "teaching run" stopped at a place picked in the code, each time the wrong one,
// and a fourth paused after every movement.)
static bool testRun = false;     // this run was started as a test
static bool testStopped = false; // Y was pressed during it
static bool testYBefore = true;  // Y's last state: a Y still held from before must be let go first
void setTestRun(bool on) {
    testRun = on;
    if (on) {
        testStopped = false;
        testYBefore = true;
    }
}
bool testRunWasStopped() { return testStopped; }
// THE TEACHING RUN (hold A, press X): the same test run, but it also stops by itself after the turn on the spot
// numbered teachStopAfterTurn, counting the turns the routine makes after it has scored. In farSide those are:
//   1  after backing off the goal, to face the run-up point
//   2  at the run-up point, to face along the wall  (the robot's version of mark 3 of the hand recording: the
//      turn on the spot before the drive alongside)
//   3  after the drive in, the turn that gets the pin out ("the shove to the left")
// 2 was used to teach the drive in and that turn; 3, from the evening of 2026-11-27, to teach what comes after
// them ("the shove to the left was good, but the rest needs work"). After the stop the drive coasts (driver
// control does that) and the rest is shown by hand with taps of Y
// Both are on the controller now (controls.cpp): hold A + X stops after turn 2 ("the old A+X position"), hold
// A + Y after turn 3. 0 = an ordinary test run
static int teachStopAfterTurn = 0;
static bool teachRun = false;
static int teachTurns = 0;
void setTeachRun(int stopAfterTurn) {
    teachStopAfterTurn = stopAfterTurn;
    teachRun = stopAfterTurn > 0;
    teachTurns = 0;
}

// L1's grab driving straight ahead without the odometry (defined below, with pins 6-8; pins 3 and 4 use it too)
std::uint32_t straightInGrab(const char* what, float heading, float maxIn, bool easeIn = false, bool asPin5 = false,
                            int maxMs = 0, float lineY = NAN, float slowToX = NAN);

namespace {
// when closeSide started: the [auton t=..s] stamps
// (2026-12-06, "like driver where once it grabs it jst stops intaking") the autons' rollers stop the moment a grab
// closes the claw, as L1 in driver control (L1_STOP_INTAKE_ON_CATCH). They kept intaking CLAW_INTAKE_AFTER_MS (2 s)
// after the grab before. Every "2 s after the grab" timer in this file reads this number; L2-style grabs (pin 5's
// straight-in, L2_GOT_PIN) still intake while they push in, then stop at the first check.
// subsystems::CLAW_INTAKE_AFTER_MS puts the 2 s back
constexpr std::uint32_t AUTON_INTAKE_AFTER_GRAB_MS = 0;
// a grab's claw close: the claw shuts and, with AUTON_INTAKE_AFTER_GRAB_MS 0, the rollers stop with it
void grabClose() {
    subsystems::setClaw(false);
    if (AUTON_INTAKE_AFTER_GRAB_MS == 0) xMotors.brake();
}
std::uint32_t runStartMs = 0;
float runS() { return (pros::millis() - runStartMs) / 1000.0f; }
// (2026-12-06, "it keeps spinning the rollers even after picking the pin up high, which leads it to push the pin out
// of the cup") the claw's rollers after a grab, in closeSide. They are meant to intake CLAW_INTAKE_AFTER_MS (2 s)
// after the claw closes and then stop, but that stop is only made inside three wait loops (liftDrive's two and
// straightInScore's): with no such loop running at the 2 s mark they ran on until the score began (startScore
// stops them), with the pin already lifted. This check runs from stopAsked(), which every wait loop calls. With the
// claw closed and the rollers still told to intake it stops them CLAW_INTAKE_AFTER_MS after it first saw that, or
// as soon as the lift is above ROLLERS_STOP_ABOVE_DEG (the pin is up high: the scores at 824 and above), whichever
// comes first, and prints what BOTH rollers were doing (the [place] line reads one of the two motors only).
// Every grab in closeSide is L1's (claw open while the rollers pull in), so a closed claw means the pin is caught.
// rollersWatchOn is false in every other routine: nothing changes there
constexpr double ROLLERS_STOP_ABOVE_DEG = 700; // lift degrees; 0 = by the time alone
bool rollersWatchOn = false;
std::uint32_t rollersHeldSince = 0; // millis() when the claw was first seen closed with the rollers intaking; 0 = not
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
    std::printf("[auton t=%.1fs] rollers stopped %lu ms after the claw closed (%s, lift at %.0f); they were turning at "
                "%.0f and %.0f rpm\n", runS(), static_cast<unsigned long>(pros::millis() - rollersHeldSince),
                high ? "the pin is up high" : "time", lift, was.size() > 0 ? was[0] : 0.0,
                was.size() > 1 ? was[1] : 0.0);
    rollersHeldSince = 0;
}
// true once Y has been pressed in a test run. Call it in every wait loop and after every step
void pinInWatch(); // (farside's: stop the intake once the pin is in, below FAR_GOT_PIN_MM)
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
    std::printf("[auton] STOPPED by Y at (%.2f, %.2f) heading %.1f. Push it by hand from here, a tap of Y at each key "
                "step\n", at.x, at.y, at.theta);
    master.rumble("..");
    return true;
}
// wait for the LemLib move that is running, or for Y
void waitMove() {
    while (chassis.isInMotion()) {
        if (stopAsked()) break;
        pros::delay(10);
    }
    chassis.waitUntilDone();
}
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
// at the start: toggleB turns this far, motor degrees
constexpr double START_TOGGLE_DEG = 360;
// farSide wiggles first: forward, back, forward again at WIGGLE_POWER, WIGGLE_MS each, the last forward
// WIGGLE_LAST_MS so it comes back in (each part first has to stop the last one). Straight motor power, not a
// LemLib drive: a 5 in moveToPoint only got about 1.2 in in 0.8 s and the drive back then counted as already there
// (2026-11-26). Driving each part by distance (5 in, back 3, forward to 5) was tried and taken out
constexpr int WIGGLE_POWER = 100; // of 127
constexpr int WIGGLE_MS = 200;
constexpr int WIGGLE_LAST_MS = 400; // was 200, then 300
constexpr int WIGGLE_BACK_MS = 300; // farSide: the back part, longer than the forward (200 to 2026-12-03)
constexpr int END_WIGGLE_FIRST_BACK_MS = 200; // closeSide's end wiggle: a back this long before its first forward (2026-12-06)
constexpr int WIGGLE_PAUSE_MS = 200; // farSide: stopped this long after the back, before going in again (2026-12-03)
// farSide after the wiggle: straight back this far, then to its first goal lifting to FAR_GOAL1_LIFT_DEG on the
// way, and score there
constexpr float FAR_BACK_IN = 10;
constexpr int FAR_BACK_TIMEOUT_MS = 1000;
constexpr float FAR_GOAL1_X = 14.5; // 2 in forward of 12.5 (facing 90: forward is +x)
constexpr float FAR_GOAL1_Y = -14.2;
constexpr float FAR_GOAL1_THETA = 90;
// (2026-12-04) the lift's zero is the real bottom stop now (the re-zero at program start, startupReset in
// controls.cpp): it was where the lift sat at power-on, which the first homing found ~275-295 above the bottom
// (read -294 / -273). The first lift of each routine, set against the old zero, goes up that much more
constexpr double STARTUP_ZERO_OFFSET_DEG = 280;
constexpr double FAR_GOAL1_LIFT_DEG = 300 + STARTUP_ZERO_OFFSET_DEG;
constexpr int TO_FAR_GOAL1_TIMEOUT_MS = 2000;
// after the score: straight back this far (the back-up after the wiggle stays FAR_BACK_IN)
constexpr float FAR_SCORE_BACK_IN = 9; // was 10 (FAR_BACK_IN), 11, then 8
// then turn on the spot to this heading, and L1's grab at the first pin (closes once there)
constexpr float FAR_TURN1_THETA = 45; // was 45, 40, 37.5, 35, 40, then 35
constexpr int FAR_TURN1_TIMEOUT_MS = 1300; // was 800: a turn that settles takes 0.8 to 1.0 s
// The pose with the claw on the wall pin, read off a Y-button mark with the robot pushed there by hand from the
// start position (2026-11-27: x 13.508, y -0.131, theta 30.903). Was 17, 0, 13 (and 13.8 before: "the odometry
// only got to about 10.5 there")
// SUPERSEDED the same day by the marks below (the first mark put it at 13.51, -0.13, 30.9; the second recording,
// 1.7 in away, is the one in use: see the note at FAR_PIN1_X)
// The wall pin's poses, from Y-button marks 4, 6 and 7 of the second hand-pushed recording (2026-11-27, robot
// pushed from the start position; mark numbers as in farSide). All three are in the same recording, so they are
// right relative to each other; against the start position they are only as good as where the robot stood when
// the program was started
constexpr float FAR_SIDE_X = 9.25;   // mark 4: alongside, facing along the wall, about to turn in
constexpr float FAR_SIDE_Y = -2.54;
constexpr float FAR_SIDE_THETA = 86.9;
// the turn along the wall turns to this (FAR_SIDE_THETA before, 2026-12-03); the run-up point still uses FAR_SIDE_THETA
constexpr float FAR_SIDE_TURN_THETA = 86.9; // 85 tried 2026-12-03, back to FAR_SIDE_THETA
// ...and is not chained: it runs until LemLib has settled it, no early exit at FAR_TURN_EXIT_DEG (2026-12-03: it
// stopped about 2 deg short, at 83 for 85, and the drive in started straight away). true = chained, as before
constexpr bool FAR_SIDE_TURN_CHAINED = true; // false (settled) tried 2026-12-03, back to chained
// TAUGHT BY HAND, second teaching run (2026-11-27): see farSide for the four marks these come from
// WHERE THE DRIVE IN STOPS. From the fifth teaching run (2026-11-27, 17:20, stopped after the turn along the wall,
// two marks): 1 = (11.76, -2.71) facing 90.3, the drive in; 2 = (13.50, 0.21) facing 29.8, after the turn. The
// drive in had been ending at about (10.9, -1.4): "too left", by 1.3 in, and 0.9 in short. Mark 2 is 3.4 in from
// mark 1 along a bearing of 30.8, within a degree of its own heading, so a turn on the spot at mark 1 followed by a
// straight push of 3.4 in lands on it: the drive in goes to mark 1 itself. Y is 0.15 in lower: the last drives in
// ended on average that much to the left of where they were sent.
// Before: (10.40, -1.92); (10.89, -1.82) ("0.5 inch further"); (10.96, -1.50) (fourth teaching run)
// (17:25) That missed the piece completely: "too far to the right, it doesn't scoop anything". A sixth teaching
// run gave the same two marks to within 0.15 in: 1 = (11.62, -2.69) facing 91.8, 2 = (13.47, 0.18) facing 28.4.
// The marks were right; turning ON THE SPOT at mark 1 was not. By hand the robot slides about 0.6 in to the LEFT
// of the straight line into mark 2 during the first 20 deg of the turn (91.8 -> 71), which is when the front-left
// edge sweeps the piece, and is back on the line by about 64 deg. So the turn is now made 0.6 in left of that line
// and 3.0 in back from mark 2, where the hand's turn was; the push then steers back onto the line. (The runs that
// were "too left" turned 1.4 to 1.6 in left of it; mark 1 itself is on it.) Y keeps the 0.15 in correction
// 2026-12-06: 1 in back, 11.96 -> 10.96. On a new field the sweep jammed: the drive in ended (11.32, -1.67) facing
// 85.3, the sweep turned 85.3 -> 75.9 in its whole 1.2 s and crept 1.34 in forward, the turn back to the tunnel did
// not move (75.9 -> 75.8), and the last drive went along the wall to x 18.1 with no pin; seen at the field as "too
// far forward", about 1 in (docs/logs/practice_1206.log). 11.96 was 0.5 in further along the wall heading (86.9)
// than (11.46, -2.28), 2026-11-27
// (same day, later) 0.5 in more, 10.96 -> 10.46: at 10.96 four runs ended the drive in at x 10.26 to 10.31 and the
// sweep went through in one (0.55 s), slowly in one (to 27.3 in the whole 1.2 s) and jammed in two (85 -> 74);
// "a splash too forward, like 0.5 inch: it's getting stuck but just there"
constexpr float FAR_IN_X = 10.46;
// (2026-12-06) this far to the robot's right (facing 86.9, right is (0.0541, -0.9985)): too close to the wall.
// (A 2 in move back made here the same day was dropped for the 10.46 above, pulled from the team's push)
constexpr float FAR_IN_RIGHT_IN = 0.25;
// 2026-12-03: 0.5 in to the robot's left (facing 86.9 along the wall, left is about +y): -2.25 -> -1.75. X barely
// moves for it (0.03 in), left as it was
constexpr float FAR_IN_Y = -1.625f - FAR_IN_RIGHT_IN * 0.9985f; // was -2.25; 2026-12-03: -1.5 too close to the wall, -1.75 too far right: halfway
                                   // (-2.625, 1 in further right, tried with the turn to FAR_GRAB_THETA, and undone)
// TEMPORARY (2026-12-03): farSide stops right after the drive in to FAR_IN_*; false = the whole routine again
constexpr bool FAR_STOP_AFTER_DRIVE_IN = false; // (true for a test on 2026-12-03)
// (2026-12-03) after the drive in: turn to FAR_GRAB_THETA, close the claw, go in up to FAR_GRAB_IN (stops when the
// sensor sees the pin), then the rest as before (back to 45, back 15 in, the last goal). false = the pin-out turn
// and the turn back to the tunnel, as before
constexpr bool FAR_GRAB_TURN = false; // (tried 2026-12-03, and undone)
constexpr float FAR_GRAB_THETA = 43; // 53 first (2026-12-03), "turn more": 10 further left (-53 for a moment by mistake)
constexpr float FAR_GRAB_IN = 6; // a guess: the old drive went 5 to 7 in
// the grab after that turn is closeSide's (grabPin: claw open, intaking, closes when the sensor sees the pin), not
// the slow drive with the claw closed; false = the slow drive (2026-12-03)
constexpr bool FAR_GRAB_L1 = false; // (true tried for a moment, 2026-12-03)
// where the push into the tunnel ends: mark 2 (sixth teaching run) and FAR_TUNNEL_PAST_IN past it along the heading
constexpr float FAR_MARK2_X = 13.47;
constexpr float FAR_MARK2_Y = 0.18;
constexpr float FAR_TUNNEL_PAST_IN = 0.4;
constexpr float FAR_OUT_THETA = 29.8;  // mark 2's heading (fifth teaching run 29.8, sixth 28.4; was 38.1, then 33.5)
// the turn back to the tunnel after getting the pin out goes this much further, to FAR_OUT_THETA + 12 = 41.8
// (2026-12-03; 29.8 before). The drive after it ("drives a little") goes along the heading this leaves
// (2026-12-06, later) 10 -> 5: 34.8, "turn more counterclockwise a little more for grabbing the pin". In the one run
// that caught it the drive in began at 38.3 and the pin pulled the robot round to 18.2 on the way
// (2026-12-06, later still) 5 -> 0: 29.8, "turn counterclockwise just a bit more: we push out successfully, but it
// doesn't intake the cup". At 34.8 the sweep pushed the piece out, the drive began at 36.0 and stuck 1.9 in along,
// ended (14.51, -0.27) heading 34.3, sensor 83 mm, after the whole 3.65 s
constexpr float FAR_BACK_TO_TUNNEL_EXTRA_DEG = 1.2; // 31.0 (2026-12-06, "turn a bit more, 2 or 3 degrees"; 3.7 = 33.5 before that, "revert to 33.5", FAR_OUT_THETA's old value). 0 = 29.8. Before: 5, 34.8; 10, 39.8 (2026-12-06: 44.8 turned a bit too far). 12 got the third cup; 20 (49.8) tried for the middle one, then 5 less (2026-12-03): 44.8
// (2026-12-06, "get rid of the sweep") false: no sweep after the claw closes at the drive in; the robot turns
// straight back to the tunnel heading (FAR_OUT_THETA + FAR_BACK_TO_TUNNEL_EXTRA_DEG) from there. true = the sweep
constexpr bool FAR_SWEEP_ON = false;
constexpr float FAR_OUT_EXTRA_DEG = 15; // how much further left that turn swings before it comes back
constexpr float FAR_PROOF_THETA = 14.8; // mark 4's heading: where the push ends
constexpr float FAR_PUSH_IN = 4.3;     // the push from the turn to mark 4, through mark 3
constexpr float FAR_HALF_TRACK_IN = 11.61f / 2; // half the drive's track width (robot-config.cpp)
constexpr float FAR_KNOCK_THETA = 36.6; // mark 5's heading: the turn at mark 4 that knocks the other piece away
constexpr float FAR_MOUTH_X = 11.31; // mark 6: at the mouth of the tunnel
constexpr float FAR_MOUTH_Y = -0.90;
// WHERE THE PUSH INTO THE TUNNEL ENDS: mark 2 of the fourth teaching run, (12.13, 0.41) facing 38.1, plus
// FAR_PUSH_EXTRA_IN further along that heading so that it cannot stop short (the wall stops it).
// Earlier values, each from a different recording: 13.46, 0.94, 29.3 (third teaching run); 11.80, -0.24, 31.3
// (hand-pushed from the start position); 13.51, -0.13, 30.9 (the first mark of all); 17, 0, 13; 13.8
// The push into the tunnel after the turn: straight ahead this far. Mark 2 is 2.1 in ahead of a turn made on the
// spot at FAR_IN; the pose reads up to 0.75 in further back after that turn; and it must not stop short ("make
// sure we are not undershooting"), so 0.35 in more. The wall stops it if that is too far: it then gives up after
// FAR_TUNNEL_PUSH_MAX_MS and the routine carries on
// the movement after the pin: where it ends (one Y mark, see farSide)
constexpr float FAR_AFTER_X = 15.38; // 1 in to the robot's right (facing about 29) of (14.51, 3.36): it missed the pin to the left
constexpr float FAR_AFTER_Y = 2.87;
constexpr float FAR_AFTER_THETA = 9.3;
// the left turn to FAR_AFTER_THETA after "drives a little": off (2026-12-03). It barely moved (about 3 deg, then
// gave up) and "back to 45" swung it straight back: a wiggle. true brings it back
constexpr bool FAR_AFTER_LEFT_TURN = false;
constexpr int FAR_AFTER_TURN_TIMEOUT_MS = 900; // the left turn after "drives a little": it barely moves and used all of
                                              // FAR_TURN1_TIMEOUT_MS (1300) every run; shorter to speed it up (2026-12-03)
constexpr float FAR_TUNNEL_PUSH_IN = 3.8; // mark 1 to mark 2 of the fifth teaching run is 3.4 in, plus 0.4 so it does not stop short (was 3.2)
constexpr int FAR_TUNNEL_PUSH_MAX_MS = 1800;
// the last move's drive now starts from the turn back to the tunnel (the push before it is gone), several inches
// further back: it ran out of time even after the push (4.3 of 5.2 in in 1.95 s), so it gets longer
constexpr int FAR_LAST_DRIVE_MAX_MS = 3500;
// "drives a little": once it stalls (both sides under FAR_DRIVE_STALL_RPM for FAR_DRIVE_STALL_MS, from
// FAR_DRIVE_STALL_IGNORE_MS in), the left side holds and the right side alone pushes forward at
// FAR_STALL_RIGHT_POWER (of 127) for up to FAR_STALL_RIGHT_MS, or until the sensor sees the pin (2026-12-03: it
// sat stalled until the 3.65 s time limit on most runs). false = as before
constexpr bool FAR_PUSH_RIGHT_ON_STALL = false; // (tried 2026-12-03 twice, reverted)
constexpr double FAR_DRIVE_STALL_RPM = 20; // motor rpm
constexpr int FAR_DRIVE_STALL_MS = 150;
constexpr int FAR_DRIVE_STALL_IGNORE_MS = 300; // to get going from a stop first
constexpr int FAR_STALL_RIGHT_POWER = 60; // (35 tried 2026-12-03)
constexpr int FAR_STALL_RIGHT_MS = 600; // (1500 tried 2026-12-03)
// no push if the claw sensor already sees something (a pin or a cup) this close when it stalls: it just stops
// there. (The drive itself stops at FAR_GOT_PIN_MM, 35; stalled runs on 2026-12-03 read 78 to 86 mm with
// something there and 119 to 287 with nothing)
constexpr std::int32_t FAR_STALL_SEES_MM = 100; // no push with a pin or cup there
// after the last move: turn back to this heading, left side forward and right side backward
constexpr float FAR_BACK45_THETA = 90; // was 45: it got stuck short of it in the tunnel; turning further, 2026-12-03
// the last score (after the grab) uses the soft scoring motion, as closeSide's second (lift down at 50%, not 80%);
// false = as before (2026-12-03)
constexpr bool FAR_SCORE2_SOFT = true;
constexpr bool FAR_HOME_LIFT_AFTER_PRELOAD = true;
// the lift height farSide grabs the tunnel pin at: where that homing leaves the lift (2026-12-06). CASCADE_LOAD (90)
// is what it was in a match and in the run that caught the pin; lower it here if the claw is still too high
// (2026-12-06, "make it the taller b height, like the one before changes today") the driver's B as it was this
// morning, CASCADE_LOAD + 200 = 290 (B is 150 above now). subsystems::CASCADE_LOAD (90) before
constexpr double FAR_GRAB_B_EXTRA_DEG = 200;
constexpr double FAR_GRAB_LIFT_DEG = subsystems::CASCADE_LOAD + FAR_GRAB_B_EXTRA_DEG; // see farSide()
// the spin back to FAR_BACK45_THETA before backing out. (2026-12-03: it got stuck in the tunnel, 1.3 s and short of
// 45; false, backing straight out the way it points, was tried for a moment: "won't work")
constexpr bool FAR_BACK45_TURN = true;
// the lift starts up to the last score's height (AUTON_LEVEL1_DEG) as that turn starts, not after the back-off
// (2026-12-03). false = after the back-off, as before
constexpr bool FAR_LIFT_ON_TURN_OUT = true;
// before that turn: the lift up to FAR_UNSTICK_LIFT_DEG, waiting FAR_UNSTICK_LIFT_WAIT_MS (2026-12-03). Stuck runs got
// free at the turn to the goal, the first move after the lift starts up to 625. 0 = no lift, as before
constexpr double FAR_UNSTICK_LIFT_DEG = 0; // (200 tried 2026-12-03, reverted)
constexpr int FAR_UNSTICK_LIFT_WAIT_MS = 200; // (0 tried 2026-12-03, reverted)
constexpr int FAR_BACK45_POWER = 127; // of 127, each side: full speed (was 50, then 90 until 2026-12-03)
// the turn back to 45 with the left side only (forward), the right side held: a swing on the right wheels instead of
// a spin on the spot, which got stuck in the tunnel (2026-12-03). false = both sides, as before
constexpr bool FAR_BACK45_LEFT_ONLY = false; // (true tried for a moment, 2026-12-03)
// the turn back to 45 as LemLib's swingToHeading with the left side locked (the right side backs it round); false =
// the full-power spin (2026-12-03)
constexpr bool FAR_BACK45_SWING = false; // (true tried 2026-12-03; back to the spin on the spot)
// then straight back this far, turn to face the first goal, and score there at alliance level 1 (500 deg)
constexpr float FAR_SCORE2_BACK_IN = 7.5; // was 10, then 15; half of 15 (2026-12-03: "back up less, like half")
// TEMPORARY (2026-12-03): farSide stops after this back-out, for measuring a new scoring point. false = it scores
constexpr bool FAR_STOP_AFTER_BACKOUT = false; // (true while the point was measured)
// the last score: 2 in to the robot's left of the first goal's point (facing 90: left is +y), same heading
// the last score's point: measured 2026-12-03 at (14.9, -8.9) facing 128.9, then moved FAR_SCORE2_FORWARD_IN further
// along that heading ("more forward": the first run with it ended 1.2 in short). (Before: (FAR_GOAL1_X,
// FAR_GOAL1_Y + 1.5) facing FAR_GOAL1_THETA, 90)
constexpr float FAR_SCORE2_THETA = 128.9;
constexpr float FAR_SCORE2_FORWARD_IN = 1.5;
// (2026-12-06) and this far to the robot's right (facing 128.9, right is (cos, -sin) = (-0.6280, -0.7782)). 0 = as before
constexpr float FAR_SCORE2_MIN_SPEED = 127; // out of 127: the drive to the last goal (see farSide)
constexpr float FAR_SCORE2_RIGHT_IN = -1; // (2026-12-06: 2, then 1, then 0, then another inch left: 1 in LEFT of the original)
constexpr float FAR_SCORE2_X = 14.9 + FAR_SCORE2_FORWARD_IN * 0.7782f - FAR_SCORE2_RIGHT_IN * 0.6280f;  // sin(128.9)
constexpr float FAR_SCORE2_Y = -8.9 + FAR_SCORE2_FORWARD_IN * -0.6280f - FAR_SCORE2_RIGHT_IN * 0.7782f; // cos(128.9)
constexpr int FAR_SCORE2_BACK_TIMEOUT_MS = 1400; // the 10 in back-ups get 1000
// the back-out holds its heading (FAR_BACK45_THETA): a straight held drive, not LemLib's moveToPoint (2026-12-03);
// false = the moveToPoint, as before
constexpr bool FAR_BACKOUT_HOLD = false; // (true tried 2026-12-03, reverted)
constexpr int FAR_BACKOUT_POWER = 80;          // of 127, each side
constexpr float FAR_BACKOUT_KP = 4;            // power per degree off the heading
constexpr float FAR_BACKOUT_MAX_TURN = 40;     // most power the steering adds or takes away
constexpr float FAR_SCORE2_BACK_EXIT_IN = 3; // that back-up ends this close to its point (the others: 2 in)
constexpr float FAR_PUSH_EXTRA_IN = 0.5;
constexpr float FAR_PIN1_THETA = 38.1;
constexpr float FAR_PIN1_X = 12.13f + FAR_PUSH_EXTRA_IN * 0.6170f; // sin 38.1
constexpr float FAR_PIN1_Y = 0.41f + FAR_PUSH_EXTRA_IN * 0.7869f;  // cos 38.1
// the way from the goal to mark 4 (not shown by hand: a guess to be checked on the robot)
constexpr float FAR_BACKOFF_X = 4.0;        // straight back off the goal to this x
// the back-off and the run-up drive end this close to their points (early exit; they waited for LemLib's 0.5 in).
// The turn and the drive in after them go to fixed headings and points, so the run-up need not be exact
constexpr float FAR_LINEUP_EXIT_IN = 2;
// the drive in to FAR_IN_* ends this close (tighter: the sweep into the tunnel starts from there)
constexpr float FAR_DRIVE_IN_EXIT_IN = 1;
// the drive in is not chained: it runs until LemLib has settled it, no early exit at FAR_DRIVE_IN_EXIT_IN
// (2026-12-03: it ended 0.6 to 0.7 in short, still moving). true = chained, as before
constexpr bool FAR_DRIVE_IN_CHAINED = true; // (false tried 2026-12-03: it swung to 57-68 deg settling, less far in)
// every settleTurn ends once within this many degrees, instead of waiting until it has settled (it used to take
// 1.1 to 1.3 s for a big turn). It may coast a degree or two on
constexpr float FAR_TURN_EXIT_DEG = 2;
// the turn back to the tunnel (to 44.8) never drops below this power (of 127) near its end, to make it faster;
// it ends as soon as it reaches or passes the heading. 0 = a normal LemLib turn, as before (2026-12-03: 450 to
// 620 ms then)
constexpr int FAR_BACK_TO_TUNNEL_MIN_SPEED = 50;
// ...and gives up after this long (it had FAR_TURN1_TIMEOUT_MS, 1300: on 2026-12-03 it sat stuck that long without
// moving once; good runs take 420 to 620 ms)
constexpr int FAR_BACK_TO_TUNNEL_TIMEOUT_MS = 700;
constexpr float FAR_SIDE_RUNUP_IN = 10;     // then to a point this far short of mark 4, on its line (was 6)
constexpr int FAR_RUNUP_TIMEOUT_MS = 2000;
constexpr float FAR_RUNUP_MAX_SPEED = 80;   // of 127
constexpr int FAR_LINE_MAX_MS = 2500;       // each slow line drive gives up after this long
// the slow line drive's speed, motor rpm (120 rpm is about 13 in/s): top speed, the rpm it may have per inch still
// to go, its slowest, the time it takes to reach top speed, and how far short of the point it lets go
constexpr float FAR_LINE_MAX_RPM = 100;    // was a flat 120 (FAR_FORWARD_RPM), then 60 (too slow, 2026-11-27)
constexpr float FAR_LINE_RPM_PER_IN = 60; // was 40
constexpr float FAR_LINE_MIN_RPM = 60;     // was 24, then 32: both stalled short of the end with the intake pushing back; then 45
constexpr float FAR_LINE_RAMP_MS = 250;
constexpr float FAR_LINE_STOP_EARLY_IN = 0.15;
constexpr int FAR_STOP_MS = 150;            // standing after each slow line drive, before the next move
// the line-up point is this far back from the pin along the pin's heading. 16.4 puts it at (5.1, -14.2), on the
// goal's own line, so backing off the goal straight reaches it
constexpr float FAR_LINEUP_IN = 16.4;
constexpr int FAR_LINEUP_TIMEOUT_MS = 1500;
// on the slow drive to the pin: steer at the pin until it is this close, then hold FAR_PIN1_THETA
constexpr float FAR_PIN_AIM_UNTIL_IN = 5;
// and give up this far past the distance it started from the pin (the wall stops it before that)
constexpr float FAR_PIN_PAST_IN = 1;
// between the turn and the pin drive: straight forward this far at FAR_FORWARD_RPM on the motors' own speed control
// (move_velocity, percent of the blue motors' 600 rpm), both sides the same, until odometry says it got there.
// Tried before: a 5 in LemLib drive (about 1.2 in in 0.8 s); 50% straight power then a step down to a slow speed
// (twitched at the switch); a ramp up, easing from 50% down to 20% and holding the heading with the inertial
// sensor (too fast); straight power under about 28 of 127 stalled
constexpr float FAR_FORWARD_IN = 16; // was 5, 10, 8, 12, 16, then 18
constexpr int FAR_FORWARD_RPM = 600 * 20 / 100; // 20%, about 13 in/s
// heading hold on that drive: each degree off FAR_TURN1_THETA moves the two sides this many rpm apart (each way),
// up to FAR_FORWARD_HOLD_MAX_RPM. 5 deg off is 50 rpm on a 120 rpm drive
constexpr float FAR_FORWARD_HOLD_RPM_PER_DEG = 5; // was 6 (sat 4.4 deg off after a turn that had not settled), then 10 (wiggled)
// the drive to the pin follows a line: degrees to turn toward the line per inch off it, and the most it may turn
constexpr float FAR_PIN_LINE_DEG_PER_IN = 3; // was 6
constexpr float FAR_PIN_LINE_MAX_DEG = 5;    // was 8
// its trace: one sample per FAR_TRACE_MS, at most FAR_TRACE_MAX of them
constexpr std::uint32_t FAR_TRACE_MS = 40;
constexpr int FAR_TRACE_MAX = 60;
// print those traces after each slow drive (false: off, 2026-11-27: about 90 lines at the end of a drive took time
// over the cable and the terminal dropped some)
constexpr bool FAR_PRINT_TRACE = false;
// the last move's drive moves on as soon as the claw sensor reads the pin this close (caught it read 16 to 27 mm; it
// already reads about 80 before the drive, so CLAW_CATCH_MM would end it at once)
constexpr std::int32_t FAR_GOT_PIN_MM = 35;
// the intake comes on this long into that last drive, once the robot is moving, not before it: started before, it
// shoved the robot about 2 in backward against the pin every time (2026-11-27 traces)
constexpr int FAR_INTAKE_AFTER_MS = 300;
// (2026-12-06, "once it detects it as in it doesn't intake anymore") in farside, with the claw closed and the intake
// running, the intake stops the moment the claw sensor reads the pin within FAR_GOT_PIN_MM (in). Checked every 10 ms
// from stopAsked(), so in every wait loop (the last drive, the turns, the score). false = it intakes on as before
constexpr bool FAR_STOP_INTAKE_WHEN_IN = true;
// (2026-12-06, "try grab it instead using open claw") the last move ("drives a little") goes in with the claw OPEN
// and intaking, and closes it once the sensor reads the pin within FAR_GOT_PIN_MM (or the drive ends). The claw
// still closes at the drive in, for the turn. false = closed through the last move, as before
constexpr bool FAR_LAST_GRAB_OPEN = false; // (tried for a moment 2026-12-06, "keep it closed nvm")
bool pinInWatchOn = false; // set for farside's run only
void pinInWatch() {
    if (!pinInWatchOn || !FAR_STOP_INTAKE_WHEN_IN || subsystems::clawOpen()) return;
    const std::int32_t told = xMotors.get_target_velocity(); // (a motor that does not answer reads a huge number)
    if (told <= 0 || told > 1000) return; // not intaking
    const std::int32_t mm = clawSensor.get_distance();
    if (mm <= 0 || mm > FAR_GOT_PIN_MM) return;
    xMotors.brake();
    std::printf("[auton t=%.1fs] pin in (sensor %d mm): intake stopped\n", runS(), static_cast<int>(mm));
}
// the turn that gets the pin out never reaches its heading (it stops about 6 deg short) and used to run out the
// whole FAR_TURN1_TIMEOUT_MS every time
constexpr int FAR_OUT_TURN_TIMEOUT_MS = 1200; // was 900 for the turn on the spot
// that turn: nearly on the spot, the right side forward and the left backward a touch slower, so the robot creeps
// forward about 0.1 in over the ~70 deg turn (forward per turn = half track x (R + L) / (R - L); with these about
// 0.12 in). (80 forward / 20 forward was tried: far too far forward)
// (2026-12-06) 64 / -62 -> 80 / -78, a quarter more, the same 2 apart: "we need a bit more power to sweep away the
// goal". It is a fixed power from the first moment (no PID, so no kI); against the piece it slowed and ran out its
// 1.2 s: 85.6 -> 61.8 while pushing 3.1 in, and 86.2 -> 27.3 (practice_1206.log). Clear of it, it took 0.55 s
constexpr int FAR_SWEEP_RIGHT_POWER = 80; // was 64
// -25 (2026-12-03): a real curve, driving forward while it turns left (the user's ask): about 2.5 in forward per
// radian, ~3 in over the ~72 deg turn. (-62, nearly on the spot, before: 0.3-1.9 in)
// SWEEP ASSIST (2026-12-06, "we still aren't turning enough, maybe some sort of pseudo PID override?"): what the
// sweep does when it stops getting anywhere, instead of holding one power until its time is up.
//  - turning slower than FAR_SWEEP_SLOW_DPS: FAR_SWEEP_BOOST_STEP more power on both sides every
//    FAR_SWEEP_WINDOW_MS, up to full power (the part that works like a PID's integral). The extra is dropped within
//    FAR_SWEEP_EASE_DEG of the heading, so it does not fly past
//  - hardly turning at all (under FAR_SWEEP_STUCK_DPS for FAR_SWEEP_STUCK_MS): straight back FAR_SWEEP_BACK_IN and
//    the turn again, FAR_SWEEP_MAX_BACKS times at most
// Why the back-off and not power alone: of 11 sweeps on the new field (practice_1206.log) 3 went through in 0.55 s
// and 7 stopped short (at 47 to 76 deg, wanted 14.8). After 6 of those 7 the turn back to the tunnel, LemLib's own
// turn asking for 84 to all 127 of power, moved the robot under 1 deg in 0.73 s: it was held, not weak. And with the
// sweep a quarter stronger (80 / -78) one stopped at 47 having shoved the robot 3.8 in instead of turning it.
// Nothing is judged for FAR_SWEEP_SPINUP_MS after the start and after each back-off. Not yet run on the robot
constexpr bool FAR_SWEEP_ASSIST = true; // false = one power until the heading or FAR_OUT_TURN_TIMEOUT_MS, as before
constexpr int FAR_SWEEP_SPINUP_MS = 200;
constexpr int FAR_SWEEP_WINDOW_MS = 50;   // the turn rate is taken over this long
constexpr float FAR_SWEEP_SLOW_DPS = 60;  // a clear sweep averages about 130 deg/s
constexpr int FAR_SWEEP_BOOST_STEP = 12;  // 80 -> 127 in four windows, 0.2 s
constexpr float FAR_SWEEP_STUCK_DPS = 15;
constexpr int FAR_SWEEP_STUCK_MS = 150;
constexpr float FAR_SWEEP_BACK_IN = 1.0;
constexpr int FAR_SWEEP_BACK_POWER = 70;
constexpr int FAR_SWEEP_BACK_MAX_MS = 300;
constexpr int FAR_SWEEP_MAX_BACKS = 2;
constexpr float FAR_SWEEP_EASE_DEG = 20;
constexpr int FAR_SWEEP_ASSIST_TIMEOUT_MS = 1800; // the whole sweep with the assist on (1200 without)
constexpr int FAR_SWEEP_LEFT_POWER = -78; // was -62 (2026-12-06, above). negative: backward (a forward curve, -25 then -10, tried 2026-12-03 and reverted)
constexpr float FAR_FORWARD_HOLD_MAX_RPM = 70; // was 60, then 40 (the last drive was pushed 20 deg left with it maxed out, 2026-11-27)
// after the drive (L1's grab running): grab, then turn to FAR_TURN3_THETA
// the nudge after the drive, before the grab: only the right side drives forward (the left holds), at
// FAR_NUDGE_POWER for FAR_NUDGE_MS, which swings the robot to the left. (Stopping once the heading had dropped
// 5 deg was tried first: 40 of 127 turned it 1 deg in 0.5 s, 90 swung 5 deg in 0.22 s)
// the swing onto the pin after the forward drive: left side held, right side forward, to this heading. 45 (the
// forward drive's heading) minus about 10, the average of what the timed nudge did. TUNE THIS on the robot:
// lower = the right side goes further round
// 35 was the first guess. A photo of a miss (2026-11-27) shows the robot about 35 to 40 deg off square to the wall
// with its LEFT arm on the wall and the pin just inside that arm, so squaring up means turning to about 5 to 13
// (the pose drive that was tried earlier used 13)
constexpr float FAR_SWING_THETA = 10;
constexpr int FAR_SWING_TIMEOUT_MS = 1500; // about 35 deg with one side
constexpr float FAR_SWING_MAX_SPEED = 64; // of 127, the nudge's old power
// (the timed nudge these replace; kept for the record)
constexpr int FAR_NUDGE_POWER = 64; // of 127: 50%
constexpr int FAR_NUDGE_MS = 1000;
constexpr float FAR_TURN3_THETA = 40; // was 45
constexpr int FAR_TURN3_TIMEOUT_MS = 1500; // was 800 for the turn on the spot
constexpr int FAR_TURN3_POWER = 64; // of 127: 50%, the right side only (backward)
constexpr int FAR_FORWARD_MAX_MS = 4500; // 9 in at 3.2 in/s is about 2.8 s; was 3500; // 2500 ran out at 28 power (17.4 of 18 in); // was 2000 before the longer slow part; 600 (for 5 in), 1000 (for 10), 1200 (for 12), 1500 (16 at 80)

// first goal: drive here, lifting on the way, and score
constexpr float GOAL_X = -13.27;
constexpr float GOAL_Y = 20.6;
constexpr float GOAL_THETA = 0;
// (2026-12-06) 2000 -> 5000: the robot starts against the wall and sometimes hangs on it before it gets away ("it
// usually does, but it just takes a while, and it's not predictable"). At 2000 a slow get-away left the drive out of
// time short of the goal. A clean run is no slower: the score starts 4 in out and the claw opening ends the drive.
// Where it may score is set by place, not by this (PRELOAD_STALL_WITHIN_IN)
// (2026-12-06, later) 5000 -> 14000: time must never decide the preload. In a match with the 5 s limit the robot hung
// on the wall, then "slammed scored onto the mat": when the clock ran out inside PRELOAD_STALL_WITHIN_IN it scored
// where it was, and outside it the routine carried on with the pin in the claw (the back-up's B reset drives the
// lift down with it, pin 1's grab opens the claw), the same to look at. The user: "its okay if we take longer for
// this movement. because if this misses everything afterwards cant score". 14 s is the rest of a 15 s period: the
// same drive just keeps going until the robot is at the goal by the odometry
constexpr int TO_GOAL_TIMEOUT_MS = 14000; // was 5000, 2000, and 3000 before that
// the preload's score: the robot drives on in at this power (held on GOAL_THETA) until the scoring motion is over,
// PRELOAD_PUSH_MAX_MS at most (2026-12-05)
constexpr int PRELOAD_PUSH_POWER = 40; // out of 127 (first guess)
constexpr int PRELOAD_PUSH_MAX_MS = 1500;
// lift height on the way to the goal, motor degrees (tried: level 1, 440; half of level 1, 220)
constexpr double TO_GOAL_LIFT_DEG = 300 + STARTUP_ZERO_OFFSET_DEG; // (300 before the startup re-zero, 2026-12-04)
constexpr int LIFT_DELAY_MS = 500; // the lift starts this long into the drive (was 100)
// closeSide's preload: the lift starts later (2026-12-06: "lift a bit later"); farSide keeps LIFT_DELAY_MS
constexpr int PRELOAD_LIFT_DELAY_MS = 700;
// (2026-12-06) closeSide leaves the wall with a swing chained into the drive to the first goal. That drive begins
// with a spin on the spot (about 0.5 s, 67 deg left in the simulator), which swings the rear-left corner about 3 in
// backward: placed tight on the wall the corner dug in and the robot never turned ("the robot sometimes gets too
// stuck into the wall in the beginning it doesnt turn"; three matches).
// Tried first the same day: straight ahead 4 in at power 80, then the drive. It came free but ended too far forward
// ("drives too forard and we get stuckkywucky", "driving forward doesnt give enough space to turn"; "Can u do a
// chained motion?").
// Now: the left side held (HOLD), the right side forward at START_SWING_POWER, so the robot turns about its left
// wheels and no corner moves backward, until it has turned START_SWING_DEG left (START_SWING_MAX_MS at most); then
// straight into the drive to the goal without stopping, already pointing most of the way to where that drive first
// aims. 35 deg moves the robot's centre about 3.4 in forward and 1.1 in left. 0 deg = no swing, the start as before
constexpr float START_SWING_DEG = 35;
constexpr int START_SWING_POWER = 90; // of 127, the right side
constexpr int START_SWING_MAX_MS = 600;
// (a min speed of 50 was tried and taken out: it also makes LemLib end the move still moving)
// (a horizontalDrift of 8 on this drive, then 6 on every pose drive, to go faster round curves: both
// tried and taken out)
// (a 5 in drive forward between the goal and scoring, 200 ms timeout, was tried and taken out)

// after each score: straight back this far, opposite to the way the robot faces
constexpr float BACK_IN = 10;
constexpr int BACK_TIMEOUT_MS = 1000;
// the drive back ends (HOLD stops it) as soon as the robot is this close to its point
// (chaining it into the pin drive, still moving, with a min speed of 50 was tried twice and taken out)
constexpr float BACK_EXIT_WITHIN_IN = 2;

// first pin: L1's grab (claw open + motors 14/16 in) while driving here, then close on it
// 1 in to the robot's right and 2 in back (facing -45 deg) of -36, 21 (tried: -36, 20; -34, 21; -36, 21;
// -34.59, 22.41; -35.29, 21.71)
constexpr float PIN_X = -33.88;
constexpr float PIN_Y = 20.30;
constexpr float PIN_THETA = -45;

// second goal: lift to level 1 alliance height while driving here, and score
// -14.3 (2026-12-03): 7 in less deep than -7.3. The robot stalls on the goal about x -18, ~11 in short of -7.3, still
// ~5 deg off: LemLib turns to the final heading only inside its last 7.5 in, so it never straightened and the left
// side wasn't in. 4 in short now, inside that range. (Squaring up on the stall, PIN1_SQUARE_UP, was tried first the
// same day: it costs time)
// -11.3 (2026-12-03, the same day): -14.3 ended 5.6 deg past 90 (95.6), the score starting 4 in out as it touched
constexpr float GOAL2_X = -11.3; // was -14.3, before that -7.3: 2 in right (+x) of -9.3 (was -13.3, then 4 in forward to -9.3)
constexpr float GOAL2_Y = 23.5; // (2026-12-05: 1 in to the robot's left, +y, from 22.5) 1 in more to the robot's right (2026-12-03, was 23.5; 24.5 before that). 24.5 was 2 in to the robot's left (facing 90 deg: left is +y) of 22.5 (tried 23.5, 21.5, 22.5)
constexpr float GOAL2_THETA = 90;
constexpr int TO_GOAL2_TIMEOUT_MS = 2500; // was 3000, then 2000 (2500 2026-12-05: ended on the timeout, 8 in short)
// levels 1-3 alliance as the autons score them: R2's own heights again, 550, 750, 950 (2026-12-01: they were kept at
// 500, 700, 900 for the autons for a few hours while R2's went up 50 for the driver, then the autons moved up too)
// the driver's alliance heights, +75 on CASCADE_ALLIANCE since 2026-12-03 (625, 825, 1025; pin 4 1175)
constexpr double AUTON_LEVEL1_DEG = subsystems::CASCADE_ALLIANCE[0] + subsystems::DRIVER_ALLIANCE_EXTRA_DEG;
constexpr double AUTON_LEVEL2_DEG = subsystems::CASCADE_ALLIANCE[1] + subsystems::DRIVER_ALLIANCE_EXTRA_DEG;
constexpr double AUTON_LEVEL3_DEG = subsystems::CASCADE_ALLIANCE[2] + subsystems::DRIVER_ALLIANCE_EXTRA_DEG;
constexpr double GOAL2_LIFT_DEG = AUTON_LEVEL1_DEG; // first pin's score: level 1 alliance, 550 (500 to 2026-12-01; 400 tried; 440 was level 1)

// second pin: grab, the same way as the first
// 6 in back (facing 47.5 deg) of -9.71, 47.13 (tried: -10, -12, -14 at 45.9; -12.53, 47.25; -11.06, 48.6; -9.71, 47.13;
// -13.40, 43.75; -17.09, 40.37; -15.62, 41.72; -14.15, 43.07; -12.06, 42.27; -14.76, 45.22). 2026-11-30: 1 in to
// the robot's left and 1 in forward (facing 47.5 deg: left is -x +y) of -14.15, 43.07
constexpr float PIN2_X = -14.08;
constexpr float PIN2_Y = 44.48;
constexpr float PIN2_THETA = 47.5;

// third goal: lift to level 2 alliance height while driving here, and score
constexpr float GOAL3_X = -11.5; // 2026-11-30 (was -10, 5 in left of -15; robot faces 180 here: its right is -x). Tried -10, -12, -15, -10, -15, -5.5, -0.5, -4.5, -7.5, -15
constexpr float GOAL3_Y = 22; // (2026-12-05: 22, as pins 3 and 4; 26 before) (24 tried 2026-12-03: the goal stops the robot at ~26, it pushed the full 2 s and twisted 6.8 deg) (facing 180: forward is -y). Tried 24, 22, 20, 28.9, 23.9, 20.9, 17.9
constexpr float GOAL3_THETA = 180;
constexpr int TO_GOAL3_TIMEOUT_MS = 2500; // was 3000, then 2000 (2500 2026-12-05: ended on the timeout)
constexpr double GOAL3_LIFT_DEG = AUTON_LEVEL2_DEG; // second pin's score: level 2 alliance, 750 (700 to 2026-12-01; 640 was level 2)

// after the third goal: B's reset (lift to the bottom and re-zeroed, roller homed) while driving straight to the
// third pin. (Backing up to -7, 46 facing 180 first was tried and taken out.) Before that drive, straight back
// this far (+y: the robot faces 180 there)
constexpr float BACK3_IN = 25; // was 20; 30 tried and taken back
// pin 5's back-up off pin 4's goal (facing 180: backing goes +y, the robot's left once it faces 90): it went 1-2 in
// too far left of pin 5, so this much less (2026-11-30)
// 24.25 (2026-11-30; 23.5 and 22.75 tried the same day)
constexpr float PIN5_BACK3_IN = BACK3_IN - 0.75;
// pin 5's turn to 90 jammed against the wall (2026-12-06; the note is at its use in closeSide): more than this far off
// 90 after the turn counts as jammed, and the robot backs straight off this far before turning again
// (2026-12-06, "it's having drift issues again") pin 5's back-up aims at the point the back-up before pin 4's grab
// aimed at (PIN5_BACK3_IN's 0.75 in shorter), instead of going PIN5_BACK3_IN straight back the way the robot faces.
// Pin 4's score leaves the robot turned 17-34 deg clockwise of 180 (the 13:00 run's path shows the goal turning it:
// 0.8 in off the line pointing 3 deg off at 1.2 s, 18 deg off 0.4 s later) and 2-3 in deeper than pins 2 and 3 stop,
// so the straight back-up ended east and short: pin 5's lane to the loader came out at y 46.1 with pins 3 and 4
// caught at 57.7 and 55.2 the same run (38.8 to 50.1 over the day; all of today's pin 3/4 catches were at 52.3 to
// 58.9). Pin 5 then reached the wall with no pin (sensor 82 mm, the closed empty claw), and goal 2 and pins 6-8, all
// measured from pin 5's grab, ran on that lane: the return timed out at 105 mm and the second drive in to goal 2
// came 8 in to the left of the first and hit it 35 deg off. The odometry itself held: the same goal and loader
// contacts read within 0.5 in of the 12:36 run's. false, or no pin 3/4 back-up this run (PIN5 TEST): as before
constexpr bool PIN5_BACK_TO_PIN4S_POINT = true;
// and it first backs this far straight, the way it faces, before steering onto the point: turning as it leaves would
// swing the open claw sideways at the stack it has just placed (as at goal 2, 2026-11-30)
constexpr float PIN5_BACK_STRAIGHT_FIRST_IN = 8;
constexpr float PIN5_BACK_POINT_MIN_IN = 15; // the point is only used if it is this far away, and
constexpr float PIN5_BACK_POINT_MAX_IN = 40; // at most this far (anything else: as before)
constexpr float PIN5_TURN_JAM_DEG = 8;
constexpr float PIN5_UNJAM_BACK_IN = 4;
constexpr int PIN5_UNJAM_BACK_TIMEOUT_MS = 800;
// after L2's grab has the pin (the sensor sees it in the claw), wait this long, still intaking, before backing away
// (2026-11-30: it backed away at once)
constexpr int PIN5_GOT_WAIT_MS = 300; // (500 before, 2026-11-30)
// pin 5's drive in: exactly this far straight ahead along 90 from where it starts (after the back-up and the turn), and
// stop there (2026-11-30). In the last full run it went 15.7 in (to x 4.3, from x -11.4) and jammed the pin and cup
// into the loader; the right spot was a little before. (Stopping when the claw sensor jumped, the claw being forced
// open, was tried the same day: the claw was still closing as the drive started, the reading went 400 -> 84 -> 270,
// and it stopped at once. A stall check and a "pin in the claw" reading were tried before that)
constexpr float PIN5_DRIVE_IN = 14.5; // (not used now: see PIN5_END_X)
// it drives in along 90 to this x and stops there, wherever it starts (2026-11-30): a set distance was exact (14.0 and
// 14.5 in driven) but the start moves with where pin 4's score ended along the goal (x -10.4, -12.1), so it ended at
// x 3.6 (good, with 14) and 2.5 (short, with 14.5)
constexpr float PIN5_END_X = 4.1; // 3.6 a little short (2026-11-30) (not used now: see PIN5_CREEP_*)
// pin 5's drive in, measured from the match loader itself (2026-11-30): a set distance or a set x was off with the
// start and the odometry. It drives in at full speed to x PIN5_CREEP_FROM_X without slowing (LemLib's minSpeed: it
// ends still moving at PIN5_CREEP_POWER) and carries straight on at PIN5_CREEP_POWER, no stop between, until the claw
// touches the loader (both sides under PIN5_TOUCH_RPM for PIN5_TOUCH_MS), then backs off PIN5_BACK_OFF_IN: the spot
// to intake from. Gives up creeping after PIN5_CREEP_MAX_IN or PIN5_CREEP_MAX_MS
constexpr float PIN5_CREEP_FROM_X = 0;    // about 4 in before where the right spot was (x 3.6-4.3 by the odometry)
// 32 (2026-11-30): at 25 the creep was so slow its normal speed was near PIN5_TOUCH_RPM: once it "touched" 4 in early
// (x 1.5, no pin), once it never felt the loader at all
// pin 5: the lift keeps going down (and outtakes) through the 0.3 s after letting go, as the preload. false = off
constexpr bool PIN5_DOWN_AFTER_LET_GO = false;
constexpr double PIN5_LIFT_OFF_FLOOR_DEG = 60; // pin 5's grab: this far above the bottom (2026-12-05: 20 still dragged; 40, then 60)
constexpr int PIN5_CREEP_POWER = 32;      // out of 127, about 25%
// and the drive in before the creep goes at most this fast (full speed, 127, before, 2026-11-30)
constexpr float PIN5_IN_MAX_SPEED = 90;
constexpr double PIN5_TOUCH_RPM = 40;     // motor rpm; creeping is about 150
constexpr int PIN5_TOUCH_MS = 50;
constexpr float PIN5_CREEP_MAX_IN = 8;
constexpr int PIN5_CREEP_MAX_MS = 2000;
constexpr float PIN5_BACK_OFF_IN = 2; // 1 before 2026-12-03 ("goes too far forward")
// the creep stops as soon as the claw sensor sees the pin in the claw (L2_GOT_PIN_MM), instead of always pushing on
// until it touches the loader (2026-12-03). false = as before
constexpr bool PIN5_STOP_ON_PIN = false; // (true tried 2026-12-03: the pin only goes in when the claw pushes into the loader)
constexpr int PIN5_BACK_OFF_TIMEOUT_MS = 600;
// pin 5's grab with the lift fully down (CASCADE_MIN), not up at B's loading height CASCADE_LOAD (2026-12-04).
// false = as before
constexpr bool PIN5_LIFT_FULLY_DOWN = true;
// pin 5 grabs as L1 does (2026-12-04): the same drive in, but the claw open, and it closes and stops the drive the moment
// the sensor reads CLAW_CATCH_MM or less (driver L1 grabs closed at 87-99 mm). It only backs off if it touched the
// loader without seeing the pin (then closes there). false = the L2 grab as before (claw closed, push into the loader)
constexpr bool PIN5_L1_GRAB = true;
constexpr float PIN5_DRIVE_EXIT_IN = 0.5; // it ends when this close to the end of the 14 in
// (pressing gently forward during the wait, both sides at 20 of 127, was tried 2026-11-30 and taken out)
constexpr int BACK3_TIMEOUT_MS = 1800; // was 1500 (for 20 in), 2100 (for 30 in)
// B's reset starts once the robot has backed this far from the goal. B finds the bottom by driving the lift down
// until it stops; started at the goal, the lift is still sitting on it, so B "found the bottom" there, zeroed the
// lift at goal height and never went down (2026-11-20)
constexpr float RESET_AFTER_BACK_IN = 6;
// the same, at the third goal (after pins 2, 3 and 4, before the BACK3_IN back-up): the stack there is tall, and
// the claw coming down 6 in out still hit it and often knocked the whole stack over (2026-11-29)
constexpr float RESET_AFTER_BACK3_IN = 15;
// a bit earlier (2026-12-04) for the B before pins 3 and 4 (RESET_AFTER_BACK3_IN, 15, before) and before pins 6-8
// (RESET_AFTER_BACK_IN, 6, before). Pins 1, 2, 5 and 9 keep theirs
constexpr float PIN34_RESET_AFTER_IN = 12;
constexpr float PIN68_RESET_AFTER_IN = 4;
// then turn on the spot to this heading before driving to the third pin
constexpr float PIN3_TURN_THETA = 90;
constexpr int PIN3_TURN_TIMEOUT_MS = 1000;

// third pin: grab, the same way as the others
// 2026-11-30: 1, 56 (was 12, 55, and 2 in to the robot's right of 57 before that). The claw catches pins 3-8 well
// before 12 (odometry x about 2-6 at the catch), so the point is now about where they are caught.
// Pins 4-8 use this point too
// pins 3 and 4's straight drive in goes this far at most (as pins 6-8's, STRAIGHT_IN_MAX_IN)
constexpr float PIN34_GRAB_MAX_IN = 19;
constexpr float PIN3_X = 1;
constexpr float PIN3_Y = 56;
// The grabs at pins 3-5 drive this far PAST the point (along the same line) and end when the claw sensor sees the
// pin: the pin is level with the robot's start x, but the drift left the robot thinking it was at the point while
// still short of the pin, and the drive ended there (2026-11-30). The farthest it can go without seeing the pin
constexpr float PIN_SEARCH_PAST_IN = 6;
// pins 5-8 go further past (2026-11-30): at 6 they all stopped at about x 5.7 with the pin still 7-8 in ahead
// (sensor 179-208 mm), and pins 7 and 8 closed on nothing
constexpr float PIN58_SEARCH_PAST_IN = 12;
// pin 5 only a little past (2026-11-30): at PIN58_SEARCH_PAST_IN its L2 grab carried on into the wall
// 6 (2026-11-30): far enough to reach the pin (full runs caught it at about x 5.6) and stop the moment the sensor
// sees it in the claw; the drive's stall check stops it if the claw is up against the match loader instead. (12 rammed
// the loader; 3 and 0, with a creep after it, were tried the same day)
constexpr float PIN5_SEARCH_PAST_IN = 6; // (2 tried 2026-11-30: the stall check is what stops it)
// pin 5's L2 drive stops if it is blocked (the claw against the match loader): both sides under PIN5_STALL_RPM for
// PIN5_STALL_MS (far more sensitive than the scoring stall check, SCORE_STALL_*). (The PIN5_CREEP_* and
// PIN5_PUSH_AFTER_STALL_MS numbers belonged to a creep on in after the drive, taken out 2026-11-30)
constexpr float PIN5_OLD_CREEP_MAX_IN = 6; // (the old creep's; not used)
constexpr float PIN5_CREEP_SPEED = 40;      // out of 127
constexpr float PIN5_STALL_RPM = 100;       // motor rpm (the old speed-only check; not used now)
// pin 5's stall check (2026-11-30): the drive is pushing (both sides commanded above PIN5_STALL_MIN_MV) but the robot
// has moved under PIN5_STALL_MOVE_IN in the last PIN5_STALL_WINDOW_MS. A check on wheel speed alone also tripped when
// the drive slowed down near its end point, and was slow to trip when it hit at speed
constexpr int PIN5_STALL_MIN_MV = 3000;
constexpr float PIN5_STALL_MOVE_IN = 0.15;
constexpr int PIN5_STALL_WINDOW_MS = 80;
constexpr int PIN5_STALL_MS = 30;
constexpr int PIN5_STALL_IGNORE_MS = 150;   // to get going from a stop first
constexpr int PIN5_CREEP_TIMEOUT_MS = 1500;
// after the stall it keeps pushing in at the creep speed this long more, before the wait (2026-11-30)
constexpr int PIN5_PUSH_AFTER_STALL_MS = 200;
constexpr float PIN3_THETA = GOAL2_THETA; // the same heading as the goal scored after the first pin (90)
// the fourth pin (the second third-pin round): pin 3's point (2026-11-30; was 2 in further forward, x PIN3_X + 2)
constexpr float PIN4_X = PIN3_X;
constexpr float PIN4_Y = PIN3_Y;
// and scored at the third goal's point (2026-11-30; was 1 in to the robot's left and 2 in forward of it, facing
// 180: left is +x, forward is -y; 2 in left before that)
// 2 in forward of the third goal's point (facing 180: forward is -y); the score starts when it stalls against the goal
// (or when the drive ends) (2026-11-30; 4 in forward, then the point itself plus a push on of up to 6 in, were tried
// the same day)
// (2026-12-06) pins 3 and 4 score PIN34_SCORE_RIGHT_IN to the robot's right of goal 3's point (facing 180: right is
// -x). Their grabs have no point to move (straight in along 90), so this is the point that moves. 0 = GOAL3_X
constexpr float PIN34_SCORE_RIGHT_IN = 0.5;
constexpr float GOAL4_X = GOAL3_X - PIN34_SCORE_RIGHT_IN;
constexpr float GOAL4_Y = 22; // 2026-11-30: y 22 for pins 3 and 4 (GOAL3_Y - 2, 24, before; pin 3 was at GOAL3_Y)
// the fifth pin: pin 3's point (2026-11-30; was 1 in to the robot's right of the fourth pin's, which was 2 in
// forward of pin 3's: 14, 54. 2 in right and 2 in left tried)
constexpr float PIN5_X = PIN3_X;
constexpr float PIN5_Y = PIN3_Y;
// then straight back this far, and to the fifth goal lifting to GOAL5_LIFT_DEG on the way, and score there
constexpr float PIN5_BACK_IN = 10;
// and while backing it moves over to the goal's y (GOAL5_Y), so the drive to the goal afterwards is straight along
// that line and doesn't run along the wall (2026-11-30). A backward moveToPoint, so it can take a while
constexpr int PIN5_BACK_TIMEOUT_MS = 1500;
// and backs most of the way to the goal in x too: it stops this far short of the goal's x (GOAL5_X), so the turn
// there has room and the drive in afterwards is short (2026-11-30; it backed only PIN5_BACK_IN, 10 in, before, then
// drove the rest of the way forwards after the turn)
// 21 with the goal at x -30 (2026-11-30), so the back-up ends at x -9 (24 with -33, 18 with -27, 26 with -35)
constexpr float GOAL5_TURN_AT_IN = 21; // (14 first: backing to x -19 ran the back of the robot into the goal; then 24)
// then the turn to face the goal: the back-up leaves the robot facing about 40, so about 130 deg
constexpr int PIN5_GOAL_TURN_TIMEOUT_MS = 1300;
// 2026-11-30: -33, 43. y 45 was set while the pin correction still moved y (+2 in on average at pin 4); with that
// taken out every score from pin 5 on went about 2 in to the robot's right (facing 270: right is +y), so 2 in left.
// (Was -33, 44: 2 in forward of -31 and 2 in right of 42; -27, 42.5 and -33, 42.5 tried the same day.)
// Tried x -29, -31, -33; y 45, 43, 42, 44, 42.5
// -35 (2026-11-30), about 5 in into the goal: every drive in to goal 2 ends against it, and the score starts on that
// stall (GOAL5_SCORE_EARLY_IN). (-30 reached the goal's face exactly; -33, -27 tried before)
// (2026-12-02) Where goal 2 stops the robot when it arrives square (the pose's x, robot against the goal): -24.4,
// -24.1 and -23.6 in three runs on two fields (2026-12-01/02), 1.6 to 9.3 deg twisted at most. The -35 above (and the
// "face about x -31") is 7 to 11 in further than the robot can go: the spot to square up at, 9 in short of -35, was
// then 2 in past the goal, so the robot met the goal still turning, 10 to 27 deg twisted and more each cycle, at
// x -18 to -22, and the grabs after it started crooked (the "drift 35-40 s in"). The goal's point is now
// GOAL5_PAST_CONTACT_IN past where it really stops, so every drive in still ends against it and scores on that stall
constexpr float GOAL5_CONTACT_X = -24;
constexpr float GOAL5_PAST_CONTACT_IN = 6;
// goal 2's aim point (pins 5-8) moved in the robot's own frame there (facing GOAL5_SIDE_THETA): to its right and
// further forward (2026-12-04: "the scoring point is too left, 1 in right and 1 in forward"). 0, 0 = as before
constexpr float GOAL5_SIDE_AIM_RIGHT_IN = 1;
constexpr float GOAL5_SIDE_AIM_FORWARD_IN = 1;
constexpr float GOAL5_X = GOAL5_CONTACT_X - GOAL5_PAST_CONTACT_IN; // -30 (-35 before, 2026-12-02)
constexpr float GOAL5_Y = 42.5; // 2 in to the robot's left of 44.5 (42 and 41.5 tried) (facing 270: left is -y), 2026-11-30 (43, 42, 44 tried)
constexpr float GOAL5_THETA = 270;
// goal 2's drives in (pins 5-8): a move to the point ending facing 270 (moveToPose), from the halfway spot, so the
// robot arrives square (2026-11-30: a plain drive to the point, moveToPoint, kept whatever heading the curve to the
// halfway spot left it on, and it never arrived at 270)
constexpr float GOAL5_DRIVE_THETA = GOAL5_THETA;
// 400 (pin 5 otherwise scores as the preload does, 2026-11-30; the preload's 300 was tried the same day)
constexpr double GOAL5_LIFT_DEG = 400;
// pin 5's score starts only at the end of the drive to the goal (or a stall against it), not SCORE_EARLY_IN out
constexpr float PIN5_SCORE_EARLY_IN = 0;
// and pins 6-8's the same way (2026-11-30): with the point inside the goal, the score starts when the robot stalls
// against the goal, not SCORE_EARLY_IN out
constexpr float GOAL5_SCORE_EARLY_IN = 0;
// the drive into goal 2's lead: LemLib's default (0.85, with the turn before it facing the drive's first steering point,
// was tried 2026-11-30 and taken out: worse)
constexpr float GOAL5_LEAD = 0.6;
// if the drive into goal 2 ends without the robot stalling against the goal, it carries straight on until it does,
// this far at most, and scores there (waitPoseThenScore's push-on, 2026-11-30)
constexpr float GOAL5_PUSH_ON_IN = 4;
// true (2026-12-01): at goal 2 the push on above always runs; a stall on the drive in only ends that drive, and the
// score starts on the push's stall (against the goal) or at its end (waitPoseThenScore's stallEndsDrive). false: a
// stall on the drive in scores there, as before
constexpr bool GOAL5_ALWAYS_PUSH = true;
// (2026-12-02) false around pins 6 and 7: on goal 2's side face the first stall is already against the goal (the push
// on moved 0.0-0.4 in after it and cost 0.2-0.5 s), so they score on it. Pins 5 and 8 still push on
bool goal5PushOn = true;
// the point on goal 2's line where the robot turns to face the goal, this far short of the goal's point (x GOAL5_X): far
// enough from the goal's face (about x -31) for the front to clear it turning (2026-11-30)
// 9 (2026-11-30; 16 before): the curve to it ends on coming within 7.5 in of it (LemLib's minSpeed exit,
// GOAL5_STAGE_EXIT_RANGE), so at 16 it stopped about (-15, 48.5) facing about 175, 6 in off the line, and the drive in
// took 1.6-2.1 s doing the rest. 7 in nearer the goal, that cut-off falls about where the spot was, and the curve has 7
// in more to reach the line first
constexpr float GOAL5_STAGE_IN = 9;
// (2026-12-02) false: no curve to the halfway spot. From the back-up out of the loader: turn on the spot to face a
// square-up spot on goal 2's line, drive straight to it, turn on the spot to face the goal (270), waited for, and the
// drive in (liftDrive) goes straight from there, square. This is the way of 2026-11-30's afternoon runs, when all
// four scored, with the spot measured from where the goal really is. Why not the curve: the back-up ends about 13 in
// from the goal (x -11 to -24) and 13.5 in to the side of its line, and LemLib ends a rolling curve 7.5 in before
// its spot, so there is no room for it to come round to 270 before the goal. Costs about 0.5 s a cycle (two turns on
// the spot). true: the curve, as before. Not yet run on the robot
constexpr bool GOAL5_CURVED_APPROACH = false;
// the square-up spot: this far before where the goal stops the robot (x -15), on goal 2's line. The robot's corners
// swing about 12 in from its centre and the goal's face is about 9 in past where it stops the centre: 6 in clear
constexpr float GOAL5_SQUARE_UP_IN = 9;
// the drive to that spot ends this close to it (HOLD stops it within about an inch more)
constexpr float GOAL5_SPOT_EXIT_IN = 1.5;
// (2026-12-02) true: score on goal 2's side face, overriding GOAL5_CURVED_APPROACH. From where the grab at the loader
// ended: straight back along 90 GOAL5_SIDE_BACK_IN, one clockwise turn to GOAL5_SIDE_THETA, straight in to the goal,
// and back the same way (back to the turn spot, counter-clockwise to 90, forwards to the loader). Two turns a cycle
// that cancel (about 300-360 deg of turning a cycle before, mostly one way), and every distance is measured from the
// grab, not from the odometry's idea of where goal 2 is. false: the approach above. Not yet run on the robot
// Measured by hand 2026-12-02 (Y marks, robot zeroed against the loader as at the end of a grab, facing 90): backed
// 32.1 in, turned by hand to 121.9 (the centre moved 4.9 in in the hand turn), pushed onto the goal 5.8 in along
// 121.6 to (+7.8 right, -39.3 back). The turn spot here is where that last line, drawn back, crosses the line
// backed along: 34.6 in back, and from there 8.9 in to the goal
constexpr bool GOAL5_SIDE_FACE = true;
// 25.9 (2026-12-03, measured by hand with a Y mark: 25.86 in back of the loader, 0.48 right, the 0.5 in not used):
// 34.6 backed too far. The turn (GOAL5_SIDE_THETA) and goal 2 stay as measured on 2026-12-02, so the drive in from
// here is longer: GOAL5_SIDE_IN 8.9 -> 13.4
// 22 (2026-12-03, later): from 25.9 it still hit goal 2; and the drive in back to 8.9 (13.4 rammed the goal: it
// stalled ~9 in out every time, at speed)
// the turn spot the back-up from the loader goes to (pins 5-8) is this far to the robot's left of pin 5's line
// (facing 90, +y; 2026-12-03). 0 = as before
constexpr float GOAL5_SIDE_BACK_LEFT_IN = 2;
constexpr float GOAL5_SIDE_BACK_IN = 20; // was 22 (2026-12-04: backed up too far), 25.9, 34.6 before that
// MEASURED BY HAND, 2026-12-03 evening (Y marks, robot pushed from where pin 5's grab ends, facing the loader; NOT
// USED YET, kept for trying next). In the code's frame (at the loader the robot faces 90; "back" is -x, "right" is
// -y), from where the grab ends:
//   back-up 25.4 in straight back (24.0 between the two marks), 0.4 in sideways
//   turn 124 deg clockwise: to 90 + 124 = 214 (the code before +15 turned to 211.6; with +15, 226.6)
//   then in to the goal, coming round further on the way: ends 34 in back and 7.5 in right of the grab's end, facing
//   90 + 142 = 232 (the code ends about 28.5 in back, 6.1 right, facing 226.6)
constexpr float GOAL5_SIDE_MEASURED_BACK_IN = 25.4;
constexpr float GOAL5_SIDE_MEASURED_TURN_THETA = 90 + 124;  // 214
constexpr float GOAL5_SIDE_MEASURED_END_BACK_IN = 34;
constexpr float GOAL5_SIDE_MEASURED_END_RIGHT_IN = 7.5;
constexpr float GOAL5_SIDE_MEASURED_END_THETA = 90 + 142;   // 232
constexpr float GOAL5_SIDE_THETA = 90 + 121.6; // 211.6 (2026-12-04: 15 less again, "turns too much" now that the
                                              // drive in holds the heading; 2026-12-03: "turn 15 degrees more", 226.6;
                                              // 211.6 before, the face measured square to that on 2026-12-02)
// pin 5 only turns to this instead (2026-12-04: "turn to 225 again"; pins 6-8 stay at GOAL5_SIDE_THETA)
constexpr float PIN5_SIDE_THETA = 225;
// SAVED, NOT USED (2026-12-04, from the user): a pose to keep for pin 5 at goal 2: x -32, y 44, facing 225
constexpr float PIN5_SAVED_X = -32;
constexpr float PIN5_SAVED_Y = 44;
constexpr float PIN5_SAVED_THETA = 225;
// the heading the current cycle turned to at the turn spot (set by backOntoGoal5Line): the drive in, and the back-up
// off the goal after the score, use it
float goal5SideThetaNow = GOAL5_SIDE_THETA;
constexpr float GOAL5_SIDE_IN = 8.9; // (13.4 tried 2026-12-03)          // turn spot to where the goal stops the robot (8.9 from 34.6 back; +8.7 in * cos 58.4 from 25.9)
// each move there and back: full speed until this close to its point, then GOAL5_SIDE_SLOW_SPEED, settling on it
// (10 in and 50 first, 2026-12-02: still overshot backing up; then 16 in and 40, settled; 10 and 60 once chained)
constexpr float GOAL5_SIDE_SLOW_IN = 10;
constexpr float GOAL5_SIDE_SLOW_SPEED = 60; // out of 127
// a move that starts already within GOAL5_SIDE_SLOW_IN (the ~9 in off the goal) runs at this the whole way instead:
// at 40 the robot never pulled itself off goal 2 and sat there until the timeout (2026-12-02; 50 had just managed)
constexpr float GOAL5_SIDE_SHORT_SPEED = 70; // out of 127
// the turn back to 90 is done once within this and turning under GOAL5_SIDE_TURN_STILL_DEG per 10 ms (2026-12-02)
constexpr float GOAL5_SIDE_TURN_DONE_DEG = 1.5;
constexpr float GOAL5_SIDE_TURN_STILL_DEG = 0.15;
// (2026-12-04, time) the turn back to 90 ends once within FAST_TURN_EXIT_DEG, still turning, as the other fast turns,
// instead of waiting until nearly stopped (0.8-1.4 s each; the grab after it holds the heading and steers onto the
// line, GOAL5_RETURN_STEER_Y). false = within GOAL5_SIDE_TURN_DONE_DEG and nearly stopped
constexpr bool GOAL5_RETURN_TURN_FAST = true;
// (2026-12-04) the drive from goal 2 to the loader (pins 6-9) steers onto pin 5's grab line (goal5SideLineY): aims
// GOAL5_RETURN_STEER_DEG_PER_IN more for every inch off it, at most GOAL5_RETURN_STEER_MAX_DEG, until the claw sensor
// sees the pin. It held 90 straight before, so the y the back-off from goal 2 ended at (which changes with how it hit
// the goal) went all the way to the pin: the grabs' y went 51.2, 50.2, 50.3, 49.4. false = held on 90
constexpr bool GOAL5_RETURN_STEER_Y = true;
// (3 per in, at most 10, 2026-12-04: the grabs still ended ~1.2 in under the line, 53.1 then 52.0, 51.9, 51.7; the
// fast turn left it at 92.8, pointing away from the line). The turn back to 90 now aims at the line too
constexpr float GOAL5_RETURN_STEER_DEG_PER_IN = 5;
constexpr float GOAL5_RETURN_STEER_MAX_DEG = 15;
// chained moves (everything there and back except the turn back to 90, 2026-12-02) end once this close to their point
constexpr float GOAL5_SIDE_CHAIN_EXIT_IN = 1.5;
// the drive back to the loader held on 90 gives up after this (about 25 in)
constexpr int GOAL5_SIDE_HELD_TIMEOUT_MS = 1500;
constexpr int GOAL5_SIDE_BACK_TIMEOUT_MS = 2000; // about 35 in
// the back-up off goal 2 after a score (about 10 in) gives up after this and turns (2026-12-04: it had
// GOAL5_SIDE_BACK_TIMEOUT_MS, 2 s; aimed at pin 5's line, GOAL5_RETURN_ON_LINE, it often can't get within
// GOAL5_SIDE_CHAIN_EXIT_IN of its point backing straight out, and sat there until the 2 s ran out)
constexpr int GOAL5_SIDE_RETURN_BACK_TIMEOUT_MS = 1000;
// (2026-12-04) that back-up is straight back the distance the drive in went (turn spot to where the score ended), held
// on GOAL5_SIDE_THETA by the inertial sensor: no point to reach, so it can't sit chasing pin 5's line. Full power,
// GOAL5_SIDE_SLOW_SPEED for the last GOAL5_SIDE_RETURN_SLOW_IN, then HOLD. false = LemLib's move to the point
// (spot.x, returnY), as before
constexpr bool GOAL5_SIDE_RETURN_SAME_DISTANCE = true;
constexpr float GOAL5_SIDE_RETURN_SLOW_IN = 3;
// (2026-12-04) and it backs this fixed amount every time, not the distance that cycle drove in: the drive in from the
// turn spot to where the goal stopped it was 3.6-9.3 in over 15 cycles in the logs, 6.3 in the middle. 0 = the
// distance it drove in
constexpr float GOAL5_SIDE_RETURN_BACK_IN = 7;
constexpr int GOAL5_SIDE_TURN_TIMEOUT_MS = 1300; // about 120 deg
// where the last grab ended and where the robot turned toward the goal (set by backOntoGoal5Line); the way back to the
// loader (wallPinCycle) returns to both
lemlib::Pose goal5SideGrabEnd(0, 0, 0), goal5SideTurnSpot(0, 0, 0);
// the line the grabs are driven along: y where pin 5's grab ended, the first of the run (NAN until then). The drive back
// to the loader steers onto it (2026-12-02: following each last grab's own line, the grabs walked 1.5 in to the right
// over the cycles and pins 7 and 8 were missed)
float goal5SideLineY = NAN;
// and the x pin 5's grab ended at (2026-12-04): every back-up to the turn spot is GOAL5_SIDE_BACK_IN from this, not from
// where that cycle's grab ended (GOAL5_SIDE_BACK_FROM_PIN5_X). Pin 7's grab once ended 5.7 in short (x -5.7 against
// pin 5's -0.2), and the turn spots for pins 7 and 8 moved 5-6 in back with it. false = from each grab, as before
// (one run with 22 in, 2026-12-04: pins 6-8 backed up too far, pin 8 turned straight into goal 2; GOAL5_SIDE_BACK_IN
// is now less)
// (false again 2026-12-04, later: with the grab now driving all the way to the pin on the sensor,
// GOAL5_RETURN_STRAIGHT_TO_PIN, where a grab ends IS the pin's real place, so 20 in back from it is the same real spot
// every cycle. Backing to pin 5's x instead went ~2.5 in further back each cycle: the x read at the pin went -1.6,
// 3.3, 6.1, 8.4 with the pin in the same place)
constexpr bool GOAL5_SIDE_BACK_FROM_PIN5_X = false;
float goal5SideLineX = NAN;
// (2026-12-04) the drive in to goal 2's side ends facing GOAL5_SIDE_THETA (a move to a pose), not only at a point: it
// met the goal at 210-223 deg, pins 6 and 8 turned 11-15 deg, after turns that all ended at ~225. false = as before
constexpr bool GOAL5_SIDE_IN_WITH_HEADING = true;
// the drive back steers at a point this far ahead on that line (smaller: sharper), and at most this far off 90
// true (2026-12-02): the drive back to the loader is LemLib's move to a pose (onto the line and facing 90), handed over
// to the grab still rolling; false: the held drive below
// (true for one run, 2026-12-02: the grabs started on the line by the odometry, y 55.9-56.1, and pins 7 and 8 missed)
constexpr bool GOAL5_SIDE_RETURN_POSE = false;
// (held drive) steer onto the line at all (false: hold 90 all the way, 2026-12-02)
// (false for one run, 2026-12-02: held on 90 alone the grabs walked 2 in right a cycle) true again the same day, with
// GOAL5_SIDE_HELD_KP and a smaller lean so 90 is held harder
constexpr bool GOAL5_SIDE_STEER_TO_LINE = false; // false again 2026-12-03: it leaned to 85 steering back onto the line, the user wants 90 held
// the held drive's own heading gain, power per degree off (STRAIGHT_IN_KP, 3, before: the robot leaned onto the line
// and reached the grab still 4-6 deg off), and its largest steering power
constexpr float GOAL5_SIDE_HELD_KP = 7;
// the back-up from a grab to the turn spot: true = held on 90 by GOAL5_SIDE_HELD_KP while it drives (2026-12-03);
// false = LemLib's move to the turn spot (goal5SideMove), as before
constexpr bool GOAL5_SIDE_BACK_HOLD_90 = true;
// (2026-12-04, time) the back-up from the loader runs full speed (no GOAL5_SIDE_SLOW_SPEED for the last
// GOAL5_SIDE_SLOW_IN) and is not braked: GOAL5_SIDE_CHAINED_EARLY_IN before the spot's x it lets go (COAST) and the turn
// to goal 2's side starts at once, the robot still rolling back through the turn. Each took 1.6-1.7 s (back, slow for
// the last 10 in, stop, turn). false = slow, braked, then the turn
constexpr bool GOAL5_SIDE_BACK_CHAINED = false; // (true tried 2026-12-04, not run: "too risky to chain")
// (2026-12-04, time) the back-up from the loader (not chained): slow for only the last GOAL5_SIDE_BACK_SLOW_IN, at
// GOAL5_SIDE_BACK_SLOW_SPEED, then braked (was the last GOAL5_SIDE_SLOW_IN 10 at GOAL5_SIDE_SLOW_SPEED 60, half the way)
constexpr float GOAL5_SIDE_BACK_SLOW_IN = 5;
constexpr float GOAL5_SIDE_BACK_SLOW_SPEED = 70; // out of 127
constexpr float GOAL5_SIDE_CHAINED_EARLY_IN = 4; // first guess at how far it rolls back while turning
// the drive back from goal 2 (pins 6-8) goes to the turn spot's x but ON the grabs' line (goal5SideLineY +
// PIN68_LEFT_IN), not the turn spot itself (2026-12-04): the clockwise turn toward goal 2 moves the robot 1-2 in to the
// right (turn spots y 52.1-52.8 against the line's 54.4), the way back went to that spot, and the grabs started 2.5-3
// in right of the line (y 51.3-51.8) and twisted to 77-86 deg. false = back to the turn spot as before
constexpr bool GOAL5_RETURN_ON_LINE = true;
// pin 5 only (2026-12-04): its back-up out of the loader starts slower, PIN5_BACK_START_SPEED for the first
// PIN5_BACK_START_IN, then full speed as the others ("drives back too fast after grabbing"). 0 in = as before
constexpr float PIN5_BACK_START_IN = 4;
constexpr int PIN5_BACK_START_SPEED = 60; // out of 127 (first guess)
// it steers back onto pin 5's line while backing: aiming at the line this far behind, leaning at most this much
constexpr float GOAL5_SIDE_BACK_LOOKAHEAD_IN = 12;
constexpr float GOAL5_SIDE_BACK_MAX_LEAN_DEG = 15;
constexpr float GOAL5_SIDE_HELD_MAX_TURN = 50;
// (12 first, 2026-12-02: it swung across the line and reached the grab facing 85)
constexpr float GOAL5_SIDE_LINE_LOOKAHEAD_IN = 24;
// and for the last this far before the grab it only holds 90, so the grab starts square
constexpr float GOAL5_SIDE_SQUARE_LAST_IN = 8;
constexpr float GOAL5_SIDE_LINE_MAX_DEG = 6; // (15 before, 2026-12-02)
constexpr float GOAL5_STAGE_EXIT_IN = 3; // the drive there ends this close to it (1.5 before, 2026-11-30: faster)
// the turns on the way to goal 2 end once within this of facing their point (2026-11-30: faster than LemLib settling)
constexpr float GOAL5_FAST_TURN_EXIT_DEG = 3;
constexpr int GOAL5_STAGE_TIMEOUT_MS = 1500;
// 50 (2026-11-30; 60, then 75, before): at 75 the curve passed the spot before it had turned round (LemLib ends a
// move with a minSpeed as soon as the robot passes its spot): pins 5-7 ended 4 in off the goal's line, pin 8 facing 177
constexpr float GOAL5_STAGE_MIN_SPEED = 50; // out of 127: the drive there doesn't slow below this
// LemLib's earlyExitRange for that curve (2026-11-30). With a minSpeed, LemLib's moveToPose ends the move the moment the
// robot comes within 7.5 in of its spot (there the carrot jumps onto the spot, which flips its "same side" test), not
// once it passes it: in the 59.4 s run all four curves ended 7.3 in from the spot facing 158-182, not 270, and the drive
// in (1.6-2.1 s each) did the rest of the turn. Just over 7.5 keeps the test from flipping, so the curve carries on
// round to 270 still rolling and ends on GOAL5_STAGE_EXIT_IN, or once past the spot (x <= its x). (0, before)
// 8 was tried for one run (2026-11-30) and taken back: inside 7.5 in LemLib only turns to the final heading, so the
// curve turned to 270 still 5-7 in to the left of goal 2's line (y 47.8-49.9) and drove parallel to it; the drive in
// then reached the goal 2-4.6 in short and 6-8 deg twisted, the grabs after started 11-18 deg off 90, and the run
// took 63.5 s (59.4 s before). Back to 0: the curve ends on entering 7.5 in again
constexpr float GOAL5_STAGE_EXIT_RANGE = 0;
// the curve to the halfway spot's lead (LemLib's moveToPose): a gentle one, it bends only about 30-60 deg (0.25, a
// tighter curve, was tried 2026-11-30 and taken back)
constexpr float GOAL5_STAGE_LEAD = 0.4;
constexpr int TO_GOAL5_TIMEOUT_MS = 2500; // about 43 in with a 180 deg turn
// after the fifth pin's score: back to the third-pin spot for a sixth pin. The robot faces 270 at the goal and the
// pin is behind it (+x), so: straight back PIN6_BACK_IN (B's reset once clear of the goal, as after the third goal),
// turn round on the spot to face 90, then the usual L1 grab (early catch) with its pose drive to the pin
constexpr float PIN6_X = PIN5_X; // the fifth pin's point (so pin 3's), same heading (90)
// the same point as pins 3-5 (2 in to the robot's right was tried twice on 2026-11-30 and taken out: the point is
// the same on every field, and the long way round reached it every time)
// 2 in to the robot's right (facing 90: right is -y) of pin 5's point (2026-11-30, with the straight drive in held on
// 90): the grabs were still too far left
constexpr float PIN6_Y = PIN5_Y - 2;
// (aiming pins 7 and 8 1.5 in further left per cycle was tried 2026-11-30 and taken out: a per-field offset. The turn
// to goal 2 goes clockwise instead, backOntoGoal5Line)
constexpr float PIN68_Y_PER_CYCLE = 0;
// pins 6-8 (wallPinCycle, the side-face way): their turn spot and the straight drive in to the grab are this far to
// the robot's left (facing 90, +y) of pin 5's line (2026-12-03). The back-up toward goal 2 after each grab stays on
// pin 5's line. 0 = as before
constexpr float PIN68_LEFT_IN = 2;
constexpr float PIN6_BACK_IN = 10;
// and while backing off the goal it moves this far toward the pin's line (+y), in one backward drive, so the curve to
// the pin afterwards has less to cross sideways (13 in from the goal's y 43) and is straight along 90 by the time it
// reaches the pin (2026-11-30: with 13 in to cross over about 17 in it reached the pin still angled)
constexpr float PIN6_BACK_TOWARD_LINE_IN = 8;
// before that, straight back off goal 2 this far with no turning, so the turn can't knock the stack over (2026-11-30)
constexpr float PIN6_STRAIGHT_OFF_GOAL_IN = 5;
constexpr float PIN6_DIAG_MIN_SPEED = 60; // out of 127: the diagonal back-up toward the pin's line // was 6 (2026-11-30): it still reached the pin angled and got blocked
constexpr int PIN6_BACK_TIMEOUT_MS = 1500;
// after backing off and turning round to 90: one curved drive (moveToPose, ending facing 90) to a point this far
// short of the pin, in line with it, then straight ahead along 90 to the pin. The one curved drive all the way to the
// pin swung out wide to its left and ran into the pins' wall before it got there (2026-11-30)
constexpr float PIN6_LINE_UP_SHORT_IN = 6; // was 10 (2026-11-30): the robot is only about 10 in past -26 after backing off
constexpr int PIN6_LINE_UP_TIMEOUT_MS = 1500;
constexpr float PIN6_LINE_UP_MAX_SPEED = 127; // (100 tried, 2026-11-30: slower for nothing)
// how far the curve aims ahead of the line-up spot (LemLib's lead, 0.6 by default): at 0.6 it aimed well behind the
// spot along the line, so the robot swung hard left, about 90, before turning back right onto the line. Small = a
// small left then a small right onto the line (2026-11-30)
// the lead of pins 6-8's curved drive to the pin (LemLib's default is 0.6): smaller = it steers closer to the pin
// itself, so a smaller turn left onto the pin's line at the start (2026-11-30)
// 0.6 (2026-11-30): at 0.4 it still wasn't facing 90 by the pin and got blocked on it (0.15 was worse)
constexpr float PIN6_LEAD = 0.6;
// the curve to the pin: LemLib's default lead, as the long way that reached the pin every time
constexpr float PIN6_CURVE_LEAD = 0.6;
// the curve hands over to a straight drive along 90 once the robot is this close to the pin in x: right at the end
// the curve still steered, and turned the robot left just before the pin, so it ended too far left every time
// (2026-11-30)
constexpr float PIN6_STRAIGHT_LAST_IN = 10;
// (2026-12-04) pins 6-9: after the turn to 90 off goal 2, the grab's straight drive held on 90 goes the whole way to
// the pin, until the claw sensor sees it: no drive to a hand-over point 10 in before where the LAST grab ended. That
// point carried each cycle's x error into the next (the grabs read x 4.0, 7.7, 9.1, 11.1 with the pin in the same
// place, the drive back creeping further in each time). No steering onto pin 5's line either. false = as before
constexpr bool GOAL5_RETURN_STRAIGHT_TO_PIN = true;
constexpr float GOAL5_RETURN_GRAB_MAX_IN = 40; // the turn to the pin is ~25-30 in
constexpr int GOAL5_RETURN_GRAB_MAX_MS = 2500;
// the straight drive to the line-up point ends this close to it (the turn to 90 and the straight grab after it fix the
// rest), instead of waiting for LemLib to settle
constexpr float PIN6_LINE_UP_EXIT_IN = 2;
constexpr int PIN6_TURN_TIMEOUT_MS = 1000; // about 180 deg on the spot, to face 90
constexpr int TO_PIN6_TIMEOUT_MS = 3000; // about 40 in
// after the sixth pin's score has completely finished, the lift goes back up to this (B still comes after)
constexpr double PIN6_LIFT_AFTER_DEG = 300;
// then straight back this far (-x: it faces 90 there), and back to the third goal's point (GOAL3_*, facing 180),
// lifting to level 3 alliance height (900 deg) on the way, and score there
constexpr float BACK4_IN = 11;
constexpr int BACK4_TIMEOUT_MS = 1000;
constexpr int RETURN_TO_GOAL3_TIMEOUT_MS = 3500; // about 30 in (was 2500: ran out, 2026-11-25)
// before that drive, turn on the spot to face the goal's point, so the drive is a straight line. One curved
// moveToPose from facing 90 to the goal facing 180 arced wide to the right (LemLib slows tight curves down) and ran
// out of time 18 and 24 in short (2026-11-25, pins 3 and 4)
constexpr int RETURN_TURN_TIMEOUT_MS = 800;
// then the whole third-pin cycle again (back up + B, turn, grab at the third pin, back up, to the third goal's
// point), this time lifting to level 4 alliance height (1020 deg). Driver control's anti-tip (controls.cpp) caps
// the drive at 80% with the lift at 1020, so this drive gets the same cap
constexpr float LEVEL4_MAX_SPEED = 127 * 0.8;
// the lift's speed (percent) every time it lifts up to a goal (was 100; 80 on pins 3 and 4 first, then all)
constexpr int LIFT_PERCENT = 80;

// after the fourth pin's score: the same back-up + B and turn to 90, then to the fifth pin's point (PIN5_*) with
// L1's grab (grabPin), motors 14/16 intaking through the PIN5_BACK_IN back-up after it. (L2's grab, claw closed
// and intaking all the way, was tried first and swapped for L1's)

// every drive to a pin
constexpr int TO_PIN_TIMEOUT_MS = 2000; // was 3000
// within this far of the pin point, finish the drive slower
constexpr float PIN_SLOW_WITHIN_IN = 3; // was 5 (pose drives end at 2 in, so about the last inch is slow)
// 50% of 127. NOTE: a moveToPose that starts inside 7.5 in of its target replaces maxSpeed with 60 (LemLib,
// moveToPose.cpp), so the robot actually gets 60 (47%) whatever this says
constexpr float PIN_SLOW_SPEED = 127 * 0.5;
constexpr int PIN_SLOW_TIMEOUT_MS = 1500;
// at the pin: wait up to this long for the claw sensor to see it (within CLAW_CATCH_MM), then close anyway
constexpr int PIN_CATCH_WAIT_MS = 200; // was 500
// pins 3, 4 and 5: from this long after the claw opens, close it as soon as the sensor sees
// something (within CLAW_CATCH_MM), even mid-drive, and end the drive there. The other pins wait for the point
constexpr std::uint32_t PIN3_CATCH_AFTER_MS = 250;
// pins 1 and 2: the same early catch (claw closes the moment the sensor sees the pin), and the drive ends there too.
// (Carrying on to the point after the catch, and allowing the catch only within 4 in of the point, were tried
// 2026-11-29)
constexpr std::uint32_t PIN12_CATCH_AFTER_MS = 250;
// and only within this far of their point: right at the start of the drive the sensor sometimes saw something 21 in
// out, the drive stopped there and the run was lost (twice, 2026-11-29). Real catches came 2.3-2.6 in out
constexpr float PIN12_CATCH_WITHIN_IN = 8;
// and only on a reading of at least this (2026-12-06). A pin coming into the open claw is first seen far out: the
// logged real catches read 57 to 99 mm. In two runs the sensor read 2 and 3 mm the moment the catch was allowed, 8 in
// out: the claw closed and the drive ended 7.2 in short of pin 1, and the robot went to the goal with no pin ("second
// ... misses"). What was against the sensor is not known. Such a reading no longer ends the drive: the robot goes on
// to the pin's point and closes there, as when the sensor sees nothing. 0 = any reading counts, as before
constexpr std::int32_t PIN12_CATCH_MIN_MM = 30;
// (2026-12-06, pin 1 "is off and you pick it up at an angle ... like the middle of a curved motion") pin 1's own,
// shorter range for the early catch. The drive to pin 1 is a curve that is only straight for its last stretch (in
// the simulator, tools/sim --move pose from the back-up spot: 10 deg off -45 at 10 in out, 6 at 8 in, 2 at 6 in,
// under 1 from 5 in), so a catch further out than that closes the claw and ends the drive mid-curve, as the two
// 7.2 in ones above did. Every real pin 1 catch in docs/logs came 2.0-3.1 in out. Pin 2 keeps PIN12_CATCH_WITHIN_IN:
// its real catches came up to 8 in out. (4 in for both pins was tried 2026-11-29, above)
constexpr float PIN1_CATCH_WITHIN_IN = 5;

// When a pose drive counts as arrived (waitPose). Same ranges as the drive's own exit settings in
// robot-config.cpp, but EITHER one ends the drive, as in moveToPoint: LemLib's moveToPose wants BOTH, so a robot
// stopped 0.6 in off (against a goal, say) sat there until the timeout
constexpr float ARRIVED_SMALL_IN = 0.5;
constexpr int ARRIVED_SMALL_MS = 200;
constexpr float ARRIVED_LARGE_IN = 3;
constexpr int ARRIVED_LARGE_MS = 500;
constexpr float ARRIVED_HEADING_DEG = 3; // and the heading within this of the target

// Every pose drive ends as soon as the robot is this close to its point (was 1, on the second pin only).
// Done in waitPose, not with LemLib's earlyExitRange: that only works together with a minSpeed, which made the
// robot miss the point. The heading may still be turning when it ends
constexpr float POSE_EXIT_WITHIN_IN = 2;

// Start R1's scoring motion (lift down until it lands, open the claw, outtake) once the robot is this close to a
// goal, while still driving, instead of after the drive. The lift takes ~0.3-0.4 s to come down from scoring
// height, so the robot is normally there before it lands. Lower it if the lift catches the edge of a goal; 0 = start
// it after the drive, as before
constexpr float SCORE_EARLY_IN = 4;
// pins 2 and 4 at their goal (2026-11-30): the drive goes all the way to the point (no POSE_EXIT_WITHIN_IN, LemLib's
// own exit ends it): every score there ended 1.5-2 in short of the point. The score still starts SCORE_EARLY_IN out
// (starting it only when the drive ended was tried the same day and taken out)
constexpr float ALL_THE_WAY_EXIT_IN = 0;
constexpr float ALL_THE_WAY_EARLY_IN = SCORE_EARLY_IN;
// pin 4's score only: no lowering SCORE_EARLY_IN out, the score starts when the drive ends or the robot stops
// against the goal (2026-11-30)
constexpr float PIN4_SCORE_EARLY_IN = 0;
// pin 4's score: the lift goes this much higher than level 4 alliance height (CASCADE_ALLIANCE[3]): 0 since level 4
// went to 1100 (2026-12-01), pin 4 scoring at 1100 as R2's fourth press does. (30 above 1020, so 1050, before; 50 tried)
constexpr double PIN4_LIFT_EXTRA_DEG = 0;
// pin 4's score: once the robot stalls against the goal it keeps pushing this long before the score starts
// (2026-11-30)
constexpr int PIN4_STALL_WAIT_MS = 300;
// pin 4's score: the robot waits this long after the scoring motion ends before backing away (2026-12-04)
constexpr int PIN4_AFTER_SCORE_MS = 300;
// pin 5's score: settles this long against goal 2 (pushing gently) before the score starts (2026-12-04)
constexpr int PIN5_SETTLE_MS = 300;
constexpr int PIN8_SETTLE_MS = 300; // pin 8's, the same (2026-12-04)
// pin 4's score: reached the point without stalling, so drive on straight ahead until it stalls against the goal, this
// far at most, then score (2026-11-30)
constexpr float PIN4_PUSH_ON_IN = 0; // off (2026-11-30; 6 was tried)
// pin 4's drive to its goal goes in slower for the last PIN4_SLOW_WITHIN_IN (2026-11-30)
constexpr float PIN4_SLOW_WITHIN_IN = 8;
constexpr float PIN4_SLOW_SPEED = 50; // out of 127 (LEVEL4_MAX_SPEED, about 100, before that)
constexpr int PUSH_ON_TIMEOUT_MS = 1000;
// the push-on's stall check starts this soon (SCORE_STALL_IGNORE_MS, 300, before): when the robot is already against
// the goal at the point it just sat there that long (2026-11-30). Long enough for a free robot to get above
// SCORE_STALL_RPM from a stop
constexpr int PUSH_ON_STALL_IGNORE_MS = 100;
// the scoring motion's lift-down speed, percent (R1's is 80 too: R1_PLACE_DOWN_PCT in controls.cpp)
constexpr int AUTON_PLACE_DOWN_PCT = 80;
// goal 2 (pins 5-8, 2026-12-04): its side face is approached at a worse angle and the pins sometimes flew up, so the
// scoring motion's lift-down and the lift up on the way there are slower. First guesses: 80 and LIFT_PERCENT (80) before
constexpr int GOAL2_PLACE_DOWN_PCT = 60; // (50 tried 2026-12-04)
constexpr int GOAL2_LIFT_PCT = 60; // (50 tried 2026-12-04)
// set around goal 2's scores: startScore uses GOAL2_PLACE_DOWN_PCT
bool goal2Score = false;
// ...or as soon as the drivetrain has stalled (against the goal) short of that: both sides under SCORE_STALL_RPM
// for SCORE_STALL_MS, from SCORE_STALL_IGNORE_MS into the drive. The first pin's score stopped against its goal
// 8-10 in short of the point every run and sat there until the 2 s timeout (2026-11-29)
constexpr double SCORE_STALL_RPM = 50; // motor rpm, of 600
constexpr int SCORE_STALL_MS = 60; // was 100 (2026-11-29)
constexpr int SCORE_STALL_IGNORE_MS = 300; // was 400 (2026-11-29)
// and the robot counts as stalled too when it has moved under SCORE_STUCK_MOVE_IN in the last SCORE_STUCK_WINDOW_MS
// (2026-11-30)
constexpr float SCORE_STUCK_MOVE_IN = 0.3;
constexpr int SCORE_STUCK_WINDOW_MS = 200;
constexpr float SCORE_STUCK_WITHIN_IN = 10;

// pins 3 and 4 (the third goal, on top of the stack): the scoring motion lets go here at the lowest, instead of
// driving the lift all the way down when it misses the stack (it read 380-392 landing on it; it went down to 11-21
// beside it, 2026-11-29). (The previous pin's score height as the floor, for pins 3, 4, 7 and 8, with the last 150
// deg down at 35% speed, was tried 2026-11-29 and taken out: it stopped scoring)
constexpr double STACK_PLACE_FLOOR_DEG = 300; // pins 3 and 7
// pin 5's score (the first on goal 2, empty): a landing only counts at or below this lift height (2026-12-03: it let
// go at 91, the pin on the rim). A guess, not yet measured: the [place] line shows where it lets go.
// macros::NO_LAND_BELOW = as before
constexpr double PIN5_LAND_BELOW_DEG = 20;
// pin 1's score, the same (2026-12-05): the landing check let go at 158 (62, 98, 125 on earlier runs), too early.
// Standing still above it for 0.4 s still lets go there
// 50 at first: the pin bottoms out on the goal at 49-72, so it mostly waited out the 0.4 s (1.1-1.5 s scores, 2026-12-05)
constexpr double PIN1_LAND_BELOW_DEG = 90;
// the preload's score, the same (2026-12-05): the lift should go further down before letting go (meant for the preload
// all along; it was put on pin 1 first by mistake, PIN1_LAND_BELOW_ON). The preload landed at 8-108 on recent runs
constexpr double PRELOAD_LAND_BELOW_DEG = 50;
constexpr bool PRELOAD_LAND_BELOW_ON = false; // off (2026-12-05): the preload scored fine without it
constexpr bool PIN1_LAND_BELOW_ON = false; // false = pin 1 lets go where it lands, as before
// pins 4 and 8 (one pin higher on the stack): the same, higher (2026-11-29; 300 was used first)
constexpr double STACK_PLACE_FLOOR_HIGH_DEG = 500;
// the fifth goal's drive has no early exit: ending 2 in out, it stopped at about -31.5 every time, short of -33
// (2026-11-29)
constexpr float GOAL5_EXIT_WITHIN_IN = 0;

// the lowest the next scoring motion may drive the lift (startScore passes it on)
double scoreFloorDeg = macros::NO_PLACE_FLOOR;
// the next scoring motion only counts a landing at or below this (macros::setPlaceLandBelowDeg; pin 5's)
double scoreLandBelowDeg = macros::NO_LAND_BELOW;
// (2026-12-03) a temporary cap, every score in the autons (then goal 2's only) at most pin 6's height (550) for a
// practice field with a wall in the way, was used for test runs that day and removed
// the next scoring motion the old way (macros::setPlaceClassic): the preload's and pin 5's scores (2026-11-29)
bool scoreClassic = false;
// a softer scoring motion: the lift down at SOFT_PLACE_DOWN_PCT and the outtake at SOFT_PLACE_OUTTAKE_PCT, for the
// scores where the pin often bounced out of the cup (pin 1's and pin 6's, 2026-11-30)
bool scoreSoft = false;
constexpr int SOFT_PLACE_DOWN_PCT = 50;    // (AUTON_PLACE_DOWN_PCT, 80, otherwise)
constexpr int SOFT_PLACE_OUTTAKE_PCT = 40; // (100 otherwise) (unused since 2026-11-30: no outtakes)
// after letting go: the preload's and pin 5's wait (scoreNoOuttake), and every other score's (2026-11-30: 300 each before)
constexpr int NO_OUTTAKE_WAIT_MS = 300;
constexpr int SCORE_AFTER_MS = 0;
// the next scoring motion lets go without the outtake afterwards, only its 0.3 s wait (pin 5's, 2026-11-30; no wait
// at all was tried the same day)
bool scoreNoOuttake = false;
// the next score's lift keeps going down after letting go, through its wait (the preload, 2026-12-05)
bool scoreDownAfterLetGo = false;

// (2026-12-03) a slip check ([odocheck] lines: tracking wheels against the drive motors' encoders, each move) was
// tried and removed the same day: no slip seen in 5 runs, and taken out in case it changed anything

// --- steps used more than once ------------------------------------------------------------------------

// Wait for the pose drive to (x, y, theta) that is running now, and end it as soon as the robot has arrived
// (see ARRIVED_*; theta NAN = any heading, for a moveToPoint), or is within `exitWithin` of the point (0 = no early exit). `eachTick` runs every 10 ms
// meanwhile. Prints how long the drive took and why it ended
void waitPose(float x, float y, float theta, float exitWithin = POSE_EXIT_WITHIN_IN, const std::function<void()>& eachTick = nullptr) {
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
    std::printf("[auton t=%.1fs] to (%.1f, %.1f, %.0f): %lu ms, %s; ended %.2f in off at (%.1f, %.1f), heading %.1f deg off\n", runS(), x,
                y, theta, static_cast<unsigned long>(pros::millis() - start), why, end.distance(target), end.x,
                end.y, std::remainder(end.theta - theta, 360.0));
}

// R1's motion (lift down onto the goal, open the claw, outtake 0.3 s), the same code as the driver's R1. Waits
// only until the claw opens: the outtake carries on in the macro task while the robot drives away. (If the
// lift never lands, the macro ends without opening the claw, and this waits for that.)
// waitOuttake: wait for the 0.3 s outtake too, as before
// (2026-12-06) once the claw is told to open the robot stays SCORE_CLAW_OPEN_WAIT_MS before it drives away (the
// lift waits the same in the macro, PLACE_OPEN_WAIT_MS): leaving at once, the claw not open yet, "the arm lifts up
// before the pin ins properly in and it eventually yanks the pins out". 0 = leave at once, as before
constexpr int SCORE_CLAW_OPEN_WAIT_MS = 100;
void finishScore(bool waitOuttake = false) {
    while (macros::isBusy() && (waitOuttake || !subsystems::clawOpen()) && !stopAsked()) pros::delay(10);
    if (!waitOuttake && subsystems::clawOpen() && !stopAsked()) pros::delay(SCORE_CLAW_OPEN_WAIT_MS);
}

// Start R1's motion in the macro task (finishScore() waits for it). Motors 14/16 stop here: the motion owns them
// from now on (it outtakes with them once the claw opens), so nothing else may drive them until it is over
void startScore() {
    if (rollersWatchOn) { // (2026-12-06) what both rollers are doing as the score starts: is one still turning?
        const std::vector<double> was = xMotors.get_actual_velocity_all();
        std::printf("[auton t=%.1fs] score starts: rollers told %d rpm, turning at %.0f and %.0f rpm, lift at %.0f\n",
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

// the next score squares up on a stall (waitPoseThenScore): pushing at SQUARE_UP_PUSH, it turns to the goal's heading
// until within SQUARE_UP_DEG (SQUARE_UP_MAX_MS at most), then scores still pushing until the claw opens
// (SQUARE_UP_PUSH_MAX_MS at most). Pin 1's score (2026-12-03)
bool scoreSquareUp = false;
// the next score: a stall starts it only this close to its point (0 = anywhere, as every score until 2026-12-06).
// Why: closeSide's preload sometimes scored at the start of its first drive, the pin put down on the floor nowhere
// near the goal ("we exited way too early ... it's kind of getting stuck in the wall"). The robot starts against the
// wall and can hang on it as it turns away. Both sides under SCORE_STALL_RPM for SCORE_STALL_MS (0.06 s) reads as
// "stopped against the goal", and that check does not look at where the robot is (the other one, SCORE_STUCK_*, has
// had a distance limit since pin 2 scored way too early on 2026-11-30). Its clock (SCORE_STALL_IGNORE_MS) starts when
// the wait starts, after the lift delay, so it is live from 1.0 s into the drive. The claw opening then ends the
// drive. Found reading the code: none of the 47 first scores in the logs kept here shows it, so the line a stall
// ignored prints (below) is what will confirm it.
// PRELOAD_STALL_WITHIN_IN: the goal is 24.5 in from the start, and real stalls on a first goal came 4 to 5 in out
// The same limit holds when the drive runs out of time: further out than this it does not score at all (the end of
// waitPoseThenScore). "Guarded by odometry location", the user's call: how long the robot hangs cannot be told
// FAR_SCORE2_STALL_WITHIN_IN: farside's second score (farSide). Its drive is about 11 in long and scores start 4 in
// out; on 2026-12-06 the one run that caught the tunnel pin put it down 8.8 in short, 0.35 s into that drive, the
// robot slow to get going after a back-out that had run out of time
float scoreStallWithinIn = 0;
// (2026-12-06, later) 10 -> 6, the user: "the robot is very close to the goal. 10 inch is like a decent amount". All
// 11 logged preload scores started 3.8 to 4.0 in out (the robot meets the goal about 4 in before its point); in
// tools/sim the robot 10 in out is still turned 22 deg and doing 26 in/s, at 6 in out 10 deg and 18 in/s. 6 leaves
// 2 in for a goal that sits closer on another field: nearer than that and the robot would push on it and never score.
// The "not getting anywhere" check (SCORE_STUCK_*) is held to the same limit now: it used its own 10 in
constexpr float PRELOAD_STALL_WITHIN_IN = 6;
constexpr float FAR_SCORE2_STALL_WITHIN_IN = 6;
constexpr bool PIN1_SQUARE_UP = false; // false = pin 1 scores where it stalls, as before
// (2026-12-06) closeSide's preload squares up on the first goal before it scores (the same square-up, 0.4 s at most).
// The user: "it always misaligns on the first goal". The robot touches the goal about 4 in before its point, and
// LemLib turns to the final heading only inside its last 7.5 in, so it has about 3.5 in to straighten: the eight
// logged first scores stalled between 4.1 deg right and 5.4 deg left of the goal's heading, and the one at 5.4 left
// (docs/logs/spin_tune_1206.log) missed. The push after it (PRELOAD_PUSH_POWER) does hold the heading, but only once
// the lift is already coming down. false = scores where it stalls, as before
constexpr bool PRELOAD_SQUARE_UP = true;
constexpr float SQUARE_UP_DEG = 1.5;
constexpr int SQUARE_UP_MAX_MS = 400;
constexpr int SQUARE_UP_PUSH = 30;          // out of 127
constexpr float SQUARE_UP_KP = 7;           // power per degree off
constexpr float SQUARE_UP_MAX_TURN = 50;
constexpr int SQUARE_UP_PUSH_MAX_MS = 1500; // the push while scoring ends here if the claw never opens
// Wait for the pose drive to the goal (x, y, theta) that is running now, starting the scoring motion once within
// SCORE_EARLY_IN of the point (or when the drive ends, if it never got that close). `eachTick` runs every 10 ms
// until scoring starts. finishScore() after it
// earlyIn: start the score this far out (0 = only when the drive ends or the robot stops)
// stallWaitMs: after a stall, keep pushing this long before starting the score
// pushOnIn > 0: if the drive ends without a stall and the score hasn't started, drive on straight ahead until the robot
// stalls (then score), this far at most (score at the end of it if it never stalls)
void waitPoseThenScore(float x, float y, float theta, const std::function<void()>& eachTick = nullptr,
                       float exitWithin = POSE_EXIT_WITHIN_IN, float earlyIn = SCORE_EARLY_IN, int stallWaitMs = 0,
                       float pushOnIn = 0, bool stallEndsDrive = false) {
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
            std::printf("[auton t=%.1fs] scoring started %.1f in from the goal\n", runS(), chassis.getPose().distance(goal));
            return;
        }
        const bool still = std::fabs(leftMotors.get_actual_velocity()) < SCORE_STALL_RPM &&
                           std::fabs(rightMotors.get_actual_velocity()) < SCORE_STALL_RPM;
        // (2026-12-06) a stall far from the point does not count for this score (scoreStallWithinIn, above); said
        // once in the log, so a run that hung at the start shows it
        const bool stallCounts = scoreStallWithinIn <= 0 || chassis.getPose().distance(goal) <= scoreStallWithinIn;
        if (still && !stallCounts && !stallIgnoredSaid && pros::millis() - driveStart >= SCORE_STALL_IGNORE_MS) {
            stallIgnoredSaid = true;
            std::printf("[auton t=%.1fs] slow %.1f in from the goal at (%.1f, %.1f) heading %.1f, %lu ms in: not the "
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
                std::printf("[auton t=%.1fs] stalled %.1f in from the goal at (%.1f, %.1f) heading %.1f, %lu ms in: "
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
                std::printf("[auton t=%.1fs] squared up on the goal: heading %.1f -> %.1f (want %.0f) in %lu ms\n",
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
                std::printf("[auton t=%.1fs] scoring started %.1f in from the goal: stalled at (%.1f, %.1f), squared up\n",
                            runS(), chassis.getPose().distance(goal), chassis.getPose().x, chassis.getPose().y);
                return;
            }
            startScore();
            started = true;
            std::printf("[auton t=%.1fs] scoring started %.1f in from the goal: stalled at (%.1f, %.1f) heading %.1f, %lu "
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
                    std::printf("[auton t=%.1fs] scoring started after pushing on %.1f in: stalled at (%.1f, %.1f) "
                                "heading %.1f\n", runS(), chassis.getPose().distance(from), chassis.getPose().x,
                                chassis.getPose().y, std::remainder(chassis.getPose().theta, 360.0f));
                }
            }
            pros::delay(10);
        }
        chassis.waitUntilDone();
        if (!started)
            std::printf("[auton t=%.1fs] pushed on %.1f in without a stall: scoring there\n", runS(),
                        chassis.getPose().distance(from));
    }
    if (!started && !stopAsked()) { // not after a Y stop in a test run
        // (2026-12-06) with scoreStallWithinIn set, a drive that ran out of time far from its point does not score
        // there either: the pin stays in the claw and the routine carries on (the place is judged by the odometry,
        // not by how long it has been: the robot frees itself from the wall, but when it does cannot be told)
        if (scoreStallWithinIn > 0 && chassis.getPose().distance(goal) > scoreStallWithinIn)
            std::printf("[auton t=%.1fs] the drive ended %.1f in from the goal at (%.1f, %.1f) heading %.1f: not "
                        "scoring there (over %.0f in out), the pin stays in the claw\n", runS(),
                        chassis.getPose().distance(goal), chassis.getPose().x, chassis.getPose().y,
                        std::remainder(chassis.getPose().theta, 360.0f), scoreStallWithinIn);
        else startScore();
    }
}

// straight back `inches`, opposite to the way the robot faces now. Waits. `once` (if given) runs once, when the
// robot has backed `onceAfterIn` (or at the end, if the drive stopped short of that)
constexpr float BACK_FAST_FROM_IN = 5;
constexpr float BACK_MIN_SPEED = 70; // out of 127 (50 before, 2026-11-30)
bool fastBackups = false; // closeSide only (set while it runs); farSide's back-ups stay as they were
// the point the last back-up aimed at (driveBack sets it), and the one the back-up before pin 4's grab aimed at
// (thirdPinCycle copies it; back3TargetSet false until then). Pin 5's back-up aims at it: PIN5_BACK_TO_PIN4S_POINT
lemlib::Pose lastBackTarget(0, 0, 0), back3Target(0, 0, 0);
bool back3TargetSet = false;
// `to` set: backs up to that point (steering onto it) instead of `inches` straight back the way the robot faces;
// `inches` then only decides whether it is a fast back-up
// minSpeed: the speed a long back-up keeps to its end (BACK_MIN_SPEED unless given)
void driveBack(float inches, int timeoutMs, const std::function<void()>& once = nullptr, float onceAfterIn = 0,
               float exitWithin = BACK_EXIT_WITHIN_IN, float minSpeed = BACK_MIN_SPEED,
               const lemlib::Pose* to = nullptr) {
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

// Where the last grab's claw closed on a pin it saw (grabPin fills it; valid = false when it closed on a timeout)
struct PinCatch {
    bool valid = false;
    lemlib::Pose pose{0, 0, 0};
    int mm = 0; // the claw sensor's reading then
};
PinCatch lastCatch;

// Pins 3-8 all come off the same spot, so where the claw catches one is a fixed place on the field. The first such
// catch of the run (pin 3) sets the reference; every later one puts the odometry back onto it, so the drift on
// the trips between the pins and the fifth goal can't add up (it reached about 16 in by pin 8, 2026-11-29: pins 3/4
// caught at x 2, pins 6/7 at x -2, pins 5/8 stopped dead at x -3). x and y are corrected, not the heading. The
// sensor's reading is allowed for (a pin seen further off means the robot is that much further back)
// On for pins 3, 4 and 5 only: goal 2's scores were more consistent before this existed, and pins 6-8 lead only to
// goal 2 (switched off for 6-8, 2026-11-29). false = no correction anywhere
// (Tried 2026-11-30: resetting the odometry onto the grab's point itself after each grab. The grab stops short of
// the point (pin 3 at x 4.0 for a point at 12), so the reset moved the robot +8 in and the third goal was missed)
// (Switched off everywhere 2026-11-30, pins 3, 4 and 5 too, and back on the same day: it helped)
// (Off again 2026-11-30, x too: the user's call, the scores were fine without it)
// (On again 2026-12-04, pins 3-9: the loader is one fixed spot, but the grab there read x 4.0, 7.7, 9.1, 11.1 for pins
// 5-8 in one run, and the drive back to the loader, aimed at the last grab's reading, crept on with it. Goal 2 no
// longer uses the odometry (the straight drive in, GOAL5_STRAIGHT_IN), the reason it was off for pins 6-8)
constexpr bool PIN_ANCHOR_ON = false; // (true 2026-12-04, one run from pin 5's catch: "doesn't work at all", off again)
// (2026-12-04) the reference is pin 5's catch, not pin 3's: pins 3 and 4 are not corrected, and pins 6-9 are put back
// onto where pin 5 was caught (if pin 5 closed without the sensor seeing it, the first catch after it is the
// reference). false = pin 3's catch, pins 4-9 corrected
constexpr bool PIN_ANCHOR_FROM_PIN5 = true;
constexpr float PIN_ANCHOR_MAX_HEADING_OFF_DEG = 15; // only when the catch was this close to facing 90
// and only when its heading is this close to pin 3's: a twisted catch (pin 4 at 10 deg, 2026-11-29) is the grab
// pushing the robot round, and the sensor then isn't looking straight down the same line
constexpr float PIN_ANCHOR_MAX_TWIST_DEG = 5;
constexpr float PIN_ANCHOR_MAX_SHIFT_IN = 25;        // a bigger correction than this is ignored as a bad reading
// the pin's position as pin 3's catch saw it (NAN until then). Both x and y: the pin sits in the middle of the claw
// when it's caught, so it is straight ahead of the robot, and pins 3-8 all come off the same spot (2026-11-29: x
// only at first)
float pinAnchorX = NAN, pinAnchorY = NAN;
// and the heading pin 3 was caught at (PIN_ANCHOR_MAX_TWIST_DEG)
float pinAnchorTheta = NAN;
void anchorOnPin(const char* which) {
    if (!PIN_ANCHOR_ON) return;
    if (!lastCatch.valid) {
        std::printf("[anchor] %s: no catch (claw closed on its timeout), not corrected\n", which);
        return;
    }
    const float off = std::remainder(lastCatch.pose.theta - PIN3_THETA, 360.0f);
    if (std::fabs(off) > PIN_ANCHOR_MAX_HEADING_OFF_DEG) {
        std::printf("[anchor] %s: caught %.1f deg off 90, not corrected\n", which, off);
        return;
    }
    // the pin: the sensor's reading straight ahead of the robot
    const float h = lemlib::degToRad(lastCatch.pose.theta);
    const float ahead = lastCatch.mm / 25.4f;
    const float seenX = lastCatch.pose.x + ahead * std::sin(h);
    const float seenY = lastCatch.pose.y + ahead * std::cos(h);
    if (!std::isnan(pinAnchorTheta) &&
        std::fabs(std::remainder(lastCatch.pose.theta - pinAnchorTheta, 360.0f)) > PIN_ANCHOR_MAX_TWIST_DEG) {
        std::printf("[anchor] %s: caught %.1f deg twisted from pin 3's heading, not corrected\n", which,
                    std::remainder(lastCatch.pose.theta - pinAnchorTheta, 360.0f));
        return;
    }
    if (std::isnan(pinAnchorX)) {
        pinAnchorX = seenX;
        pinAnchorY = seenY;
        pinAnchorTheta = lastCatch.pose.theta;
        std::printf("[anchor] %s: reference set, pin at (%.1f, %.1f), heading %.1f\n", which, seenX, seenY,
                    pinAnchorTheta);
        return;
    }
    // x only (2026-11-30): the sensor looks straight ahead along 90, so it measures x. The y it gives is just the y the
    // robot was driving along (the claw catches a pin a couple of inches off centre too): pin 4 was always caught
    // 1.5-3 in lower than pin 3, and correcting y by that put pin 4's score 2-5 in out front to back
    const float dx = pinAnchorX - seenX;
    constexpr float dy = 0;
    if (std::hypot(dx, dy) > PIN_ANCHOR_MAX_SHIFT_IN) {
        std::printf("[anchor] %s: correction (%+.1f, %+.1f) in too big, ignored\n", which, dx, dy);
        return;
    }
    // (the heading was put back onto pin 3's too, 2026-11-29, and taken out: pin 4 was caught really 10 deg twisted,
    // the "fix" of +9.9 deg made the heading wrong and its score stalled 10 in short)
    const lemlib::Pose now = chassis.getPose();
    chassis.setPose(now.x + dx, now.y + dy, now.theta);
    std::printf("[anchor] %s: pin seen at (%.1f, %.1f), reference (%.1f, %.1f): moved (%+.1f, %+.1f) in, now (%.1f, "
                "%.1f)\n", which, seenX, seenY, pinAnchorX, pinAnchorY, dx, dy, now.x + dx, now.y + dy);
}

// L1's grab at a pin: claw open and motors 14/16 in while driving to (x, y, theta), full speed until within
// PIN_SLOW_WITHIN_IN, then slower; at the point close the claw as soon as the sensor sees the pin (or after
// PIN_CATCH_WAIT_MS anyway). Motors 14/16 are left intaking: L1 keeps them on CLAW_INTAKE_AFTER_MS more.
// exitWithin > 0: end the drive as soon as the robot is that close to the point (HOLD then stops it)
// @return millis() when the claw closed, for stopping them
// theta NAN: no final heading, the drives are moveToPoint instead of moveToPose
// catchAfterMs > 0: from that long after the claw opens, close as soon as the sensor sees something; with
// stopOnCatch, end the drive there too (pins 3-5), otherwise carry on to the point (pins 1 and 2)
// catchWithinIn > 0: the early catch only within that far of the point
std::uint32_t grabPin(float x, float y, float theta, float exitWithin = POSE_EXIT_WITHIN_IN,
                      std::uint32_t catchAfterMs = 0, bool stopOnCatch = true, int timeoutMs = TO_PIN_TIMEOUT_MS,
                      float catchWithinIn = 0, float lead = 0.6) {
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
    std::printf("[auton t=%.1fs] pin (%.1f, %.1f): claw closed (%s, sensor %d mm, %.1f in from the point; early "
                "catch %.1f in out)\n", runS(), x, y, caught ? "caught on the way" : waited < PIN_CATCH_WAIT_MS ? "caught" : "timed out",
                static_cast<int>(clawSensor.get_distance()), chassis.getPose().distance(pin), caughtAtIn);
    if (!anyHeading) { // (2026-12-06, pin 1 "is off and picked up at an angle": the line above has no heading)
        const lemlib::Pose at = lastCatch.valid ? lastCatch.pose : chassis.getPose();
        const float tRad = lemlib::degToRad(theta);
        std::printf("[auton t=%.1fs] pin (%.1f, %.1f): robot at (%.1f, %.1f) heading %.1f when the claw closed (wanted "
                    "%.1f), %.1f in to the right of its line in, %.1f in short of the point\n", runS(), x, y, at.x, at.y,
                    std::remainder(at.theta, 360.0f), theta,
                    (at.x - x) * std::cos(tRad) - (at.y - y) * std::sin(tRad),
                    -((at.x - x) * std::sin(tRad) + (at.y - y) * std::cos(tRad)));
    }
    return closedAt;
}

// With the claw closed the sensor reads about 80 mm with nothing in it (CLAW_CATCH_MM, 100, saw a pin at once), and
// 16-27 mm with a pin in (the same as FAR_GOT_PIN_MM, farSide's closed-claw drive, 2026-11-27/29)
constexpr std::int32_t L2_GOT_PIN_MM = 35;
// pin 5 stops sooner, with the pin at the mouth of the claw, and leaves the intake to pull the pin and cup in during the
// wait (PIN5_GOT_WAIT_MS): at 35 it pushed on past 43 mm until the stall check stopped it, by then shoving the match
// loader, and the claw hooked on it (2026-11-30). (The closed, empty claw reads about 80)
// 65 (2026-11-30): at 50 it got to the right spot to intake from, but drove on into the loader until the sensor read
// 19, jamming the pin and cup so the intake couldn't take them and the back-up couldn't pull away
constexpr std::int32_t PIN5_GOT_PIN_MM = 65; // (not used now: see PIN5_OPEN_RISE_MM)
// pin 5's drive stops when the claw is forced open: the claw sensor then sees further, so its reading jumps this far
// above where it started (the closed, empty claw reads about 80; the misses ended at 109-226), on PIN5_OPEN_READS
// readings in a row (2026-11-30). Its stall check and the "pin in the claw" reading are off: the robot only stalls once
// it is already pushing the loader, and the pin never gets fully in
constexpr std::int32_t PIN5_OPEN_RISE_MM = 25; // (not used now: tried 2026-11-30, it stopped at once, see below)
constexpr int PIN5_OPEN_READS = 2;
constexpr int PIN5_OPEN_IGNORE_MS = 200; // the first readings of the drive set where it started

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
    std::printf("[auton t=%.1fs] L2 grab at (%.1f, %.1f): %.1f in from the point, sensor %d mm now%s%s\n", runS(), x,
                y, chassis.getPose().distance(pin), static_cast<int>(clawSensor.get_distance()),
                lastCatch.valid ? "" : " (never saw the pin on the way)", stalled ? ", stalled" : "");
    if (openRiseMm > 0) {
        std::printf("[auton] L2 grab: claw %s (started at %d mm)\n", opened ? "forced open: stopped" : "never forced open",
                    static_cast<int>(baseMm));
        std::printf("[L2 trace] mm every 20 ms:");
        for (int i = 0; i < traceN; i++) std::printf(" %d", traceMm[i]);
        std::printf("\n");
    }
    return pros::millis();
}

// liftDrive's stall check before its slow-down point counts only this close to the goal's point (2026-12-06; goals
// have been met up to 8.7 in out)
constexpr float LIFT_DRIVE_STALL_WITHIN_IN = 12;
// after a grab: lift to `liftDeg` while driving to the goal (x, y, theta), scoring on the way in (finishScore()
// after it). Motors 14/16 keep
// intaking CLAW_INTAKE_AFTER_MS after the grab (`closedAt`, from grabPin), as L1 does, during the drive
// lead: the moveToPose's lead (LemLib's default 0.6; goal 2 uses GOAL5_LEAD)
void liftDrive(double liftDeg, float x, float y, float theta, int timeoutMs, std::uint32_t closedAt,
               float maxSpeed = 127, int liftPercent = LIFT_PERCENT, float exitWithin = POSE_EXIT_WITHIN_IN,
               double placeFloorDeg = macros::NO_PLACE_FLOOR, float earlyIn = SCORE_EARLY_IN, int stallWaitMs = 0,
               float pushOnIn = 0, float lead = 0.6, float slowWithinIn = 0, float slowSpeed = 127,
               bool stallEndsDrive = false, float minSpeed = 0) {
    scoreFloorDeg = placeFloorDeg;
    // B's reset must be over before lifting, or the two fight over the lift (normally long over by now)
    while (macros::isRunning(macros::Macro::ResetAll)) pros::delay(10);
    cascade.move_absolute(liftDeg, subsystems::rpm(liftPercent));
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
                std::printf("[auton t=%.1fs] met the goal %.1f in out, before the slow-down point (%.0f in), at (%.1f, "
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
    waitPoseThenScore(x, y, theta, [closedAt] {
        if (pros::millis() - closedAt >= AUTON_INTAKE_AFTER_GRAB_MS) xMotors.brake();
    }, exitWithin, earlyIn, stallWaitMs, pushOnIn, stallEndsDrive);
    scoreFloorDeg = macros::NO_PLACE_FLOOR; // (startScore has already passed it on)
    // (if scoring started before the 2 s were up, startScore() stopped the intake: the outtake comes next anyway)
}

// turnToPoint that ends once within FAST_TURN_EXIT_DEG of facing (x, y), instead of waiting for LemLib to settle
// (200-500 ms): for turns followed by a move to a pose, which corrects the rest (pins 1-4's turns to their goals,
// 2026-11-30)
constexpr float FAST_TURN_EXIT_DEG = 3;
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

// The lift rides on its bottom stop while the robot backs off a goal and turns round, and comes up to the loading
// height (CASCADE_LOAD) only as the drive in to the pin starts (2026-12-02). Before, B's reset took it straight back
// up to CASCADE_LOAD and it rode there. The intake hangs on the lift on rubber bands: on the stop it cannot swing.
// Pins 3 to 9 only: pins 1 and 2 start their grab while B's reset is still running, and stay as they were.
// false = as before. Not yet run on the robot
constexpr bool LIFT_DOWN_WHILE_DRIVING = true;
// closeSide's grab height (2026-12-04): the driver's B height (CASCADE_LOAD + B_LIFT_EXTRA_DEG in controls.cpp, 295)
// tried in the auton too, for pins 1-4 and 6-9 (pin 5 stays fully down, PIN5_LIFT_FULLY_DOWN). false = CASCADE_LOAD (90)
constexpr bool AUTON_LOAD_AS_DRIVER_B = true;
// (2026-12-05) the driver's B height itself (DRIVER_B_EXTRA_DEG, shared), not a copy of it (205, then out of step)
constexpr double AUTON_LOAD_DEG = AUTON_LOAD_AS_DRIVER_B ? subsystems::CASCADE_LOAD + subsystems::DRIVER_B_EXTRA_DEG
                                                         : subsystems::CASCADE_LOAD;
// pins 1 and 2 grab at the old B height, CASCADE_LOAD (90), not AUTON_LOAD_DEG (2026-12-04). false = AUTON_LOAD_DEG
constexpr bool PIN12_OLD_B = false; // (2026-12-06) pin 1 at the new B height too
constexpr double PIN12_LOAD_DEG = PIN12_OLD_B ? subsystems::CASCADE_LOAD : AUTON_LOAD_DEG;
// (2026-12-06) pin 2 grabs at the new B height after all (90 was too low). false = PIN12_LOAD_DEG, as pin 1
constexpr bool PIN2_NEW_B = true;
constexpr double PIN2_LOAD_DEG = PIN2_NEW_B ? AUTON_LOAD_DEG : PIN12_LOAD_DEG;
// pins 3 and 4: B's reset goes straight up to AUTON_LOAD_DEG and the lift rides there through the turn, instead of
// staying on the bottom until the drive in starts (LIFT_DOWN_WHILE_DRIVING) (2026-12-04). false = as before
constexpr bool PIN34_B_UP_WHILE_TURNING = true;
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

// After a turn: nudge the robot round on the spot until its heading is within EXACT_TURN_DEG of `heading`. Power is
// EXACT_TURN_KP per degree off, at least EXACT_TURN_MIN_POWER (LemLib's own turn is too weak a degree or two out to
// move the robot, and the team's ends still spinning), HOLD brakes it at the end. Gives up after EXACT_TURN_TIMEOUT_MS.
// For pin 5's turn to 90 (2026-11-30)
constexpr float EXACT_TURN_DEG = 1; // (0.5 before, 2026-11-30: pin 5 sat there 0.5-0.75 s)
constexpr float EXACT_TURN_KP = 3;          // power out of 127 per degree off
constexpr float EXACT_TURN_MIN_POWER = 20;  // out of 127: just enough to move the robot on the spot (first guess)
constexpr float EXACT_TURN_MAX_POWER = 45;
constexpr int EXACT_TURN_TIMEOUT_MS = 600;
// It first lets the robot stop turning (a turn before it may have ended early, still spinning), and it ends only once
// the heading has stayed within EXACT_TURN_DEG for EXACT_TURN_HOLD_MS: ending the moment it was within, while still
// moving, let it carry on 1-5 deg past (goal 2, 2026-11-30)
constexpr int EXACT_TURN_SETTLE_MAX_MS = 120;  // wait at most this long for the robot to stop turning first (300 before, 2026-11-30)
constexpr float EXACT_TURN_STILL_DEG = 0.1;    // "stopped": under this much heading change in 10 ms
constexpr int EXACT_TURN_HOLD_MS = 30; // (60 before, 2026-11-30: it sat 0.5-0.75 s at pin 5)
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
    std::printf("[auton t=%.1fs] %s: exact turn to %.1f, heading %.2f -> %.2f after %u ms\n", runS(), what, heading,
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

// From just after scoring at the third goal: back away (B's reset once clear of the goal), turn, grab the third
// pin, back away from it, then lift to `liftDeg` while driving back to the third goal's point, and score there.
// Waits until the claw opens on the goal
// allTheWay: the drive to the goal goes all the way to the point (ALL_THE_WAY_EXIT_IN); earlyIn: the score starts
// that far out (0 = when the drive ends or the robot stops)
// (2026-12-04) pins 3 and 4 line up before goal 3: a drive to a spot straight up from the goal's point
// (PIN34_LINEUP_ABOVE_IN further along +y), a turn there to face GOAL3_THETA, then the drive in as before. The one
// move to the pose from the pin swung the robot ~27 deg off the goal toward its carrot (lead 0.6, ~21 in up the line),
// and the goal stopped it 4-7 in short, still mid-curve, 6-7 deg twisted and off to the side. From the line the
// carrot lies on the line, so the drive in goes straight. The lift starts up as the line-up drive starts. false = as
// before (turn to the goal's point, one move to the pose)
constexpr bool PIN34_LINE_UP = true;
constexpr float PIN34_LINEUP_ABOVE_IN = 16; // the goal stops the robot ~4 in before the point: ~12 in clear of it
constexpr float PIN34_LINEUP_EXIT_IN = 1;   // the drive to the spot hands over this close (3 tried 2026-12-04: handed over
                                            // 2.5 in early, the turn swung it 1-2 in off the line)
constexpr int PIN34_LINEUP_TIMEOUT_MS = 1500;
constexpr int PIN34_LINEUP_TURN_TIMEOUT_MS = 900;
// (2026-12-04) one curved move onto the spot ending facing GOAL3_THETA. false = the drive to the spot and the turn
// (that worked well but stopped dead at the spot: it is now chained, below)
constexpr bool PIN34_LINEUP_SMOOTH = false;
// the drive to the spot never slows below this (chained into the turn; LemLib's own slowing to a stop at the spot was
// the "sudden stop", 2026-12-04), and the drive and the turn hand over coasting, not braking
// pin 4 (the lift all the way up): the line-up drive and turn gentler, so it doesn't rock (2026-12-04: it tipped back and
// forth, lifted its wheels, and the odometry counted the spinning as moving: stopped 10 in short for 3 s)
constexpr float PIN4_LINEUP_MAX_SPEED = LEVEL4_MAX_SPEED; // 80%, as pin 4's drive in (70 before, 2026-12-04)
constexpr float PIN4_LINEUP_TURN_MAX_SPEED = 60; // out of 127, the turn to 180
constexpr float PIN34_LINEUP_MIN_SPEED = 30; // out of 127 (50 tried 2026-12-04: same run as the 3 in hand-over)
// (2026-12-04) pin 4's drive in from the line-up: no LemLib move. Straight at GOAL3_THETA, the power climbing gently
// from 0 to PIN4_IN_POWER, held there, then eased linearly down to PIN4_IN_END_POWER over the last PIN4_IN_EASE_IN;
// the score starts on the stall at the goal (or there), pushing gently on. It still tipped with LemLib's drive: a HOLD
// stop after the turn, then the "slower for the last 8 in" restarting the move (power dropped and climbed again), and
// it ended 9.7 in short, 17 deg twisted. The line-up turn hands over coasting. false = liftDrive, as pin 3
constexpr bool PIN4_SMOOTH_IN = false; // (replaced the same day by PIN4_CURVE_IN: "this won't work", the turn on the
                                       // spot still stopped it)
// (2026-12-04) pin 4 from the pin to the goal in one motion: after the turn toward the line-up spot, one drive at a
// steady PIN4_CURVE_POWER (climbing to it at PIN4_IN_RAMP_PER_TICK) that steers itself onto the line x = goal's x
// facing GOAL3_THETA (aiming PIN4_CURVE_DEG_PER_IN more for every inch off it, at most PIN4_CURVE_MAX_DEG) and keeps
// the same power into the goal: no stop at the spot, no turn on the spot, no speed change. The score starts on the
// stall at the goal (or past its point). false = the line-up and the drive in above
constexpr bool PIN4_CURVE_IN = true;
constexpr int PIN4_CURVE_POWER = 60;          // out of 127 (first guess)
constexpr float PIN4_CURVE_DEG_PER_IN = 3;
// (2026-12-04, "still too unstable": hit the goal at -150.7 once, -168.4 the next run) gentler: aims at most 20 deg off
// 180 (45 before) and corrects the heading with at most PIN4_CURVE_MAX_TURN (30, as the straight drives, before); the
// turn toward the spot at PIN4_LINEUP_TURN_MAX_SPEED (full speed before, the lift rising); the climb to
// PIN4_CURVE_POWER slower (PIN4_CURVE_RAMP_PER_TICK, PIN4_IN_RAMP_PER_TICK 3 before)
constexpr float PIN4_CURVE_MAX_DEG = 20;
constexpr int PIN4_CURVE_MAX_TURN = 15;
constexpr int PIN4_CURVE_RAMP_PER_TICK = 2; // 0 to 60 in 0.3 s
constexpr int PIN4_CURVE_TIMEOUT_MS = 3000;
// (2026-12-06) the curve's path, printed as one line after it: every PIN4_TRACE_EVERY_MS where the robot was, how far
// clockwise of GOAL3_THETA it pointed and how far clockwise it was aiming. In four runs it met the goal 1.1-1.7 in
// past the line (x -12.6 to -13.2 for -11.5) still pointing 17-34 deg clockwise of 180, with the turn balance on and
// off, and only the end was logged: this shows whether it starts too far from the line, turns back too slowly
// (PIN4_CURVE_MAX_TURN), or is turned by the goal when it hits it
constexpr int PIN4_TRACE_EVERY_MS = 200;
constexpr float PIN4_IN_IN = 17;          // the line-up spot (16 above the point) to just past the point
constexpr int PIN4_IN_POWER = 60;         // out of 127 (first guess)
constexpr int PIN4_IN_END_POWER = 40;     // out of 127, at the end of the ease
constexpr float PIN4_IN_EASE_IN = 8;
constexpr int PIN4_IN_RAMP_PER_TICK = 3;  // power per 10 ms while climbing: 0 to 60 in 0.2 s
constexpr int PIN4_IN_TIMEOUT_MS = 2500;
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
            std::printf("[auton t=%.1fs] pin 3/4: lined up (no stop) at (%.1f, %.1f) (spot (%.1f, %.1f)), heading %.1f\n",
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
        std::printf("[auton t=%.1fs] pin 3/4: lined up at (%.1f, %.1f) (spot (%.1f, %.1f)), heading %.1f after the "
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
    if (minSpeed > 0) chassis.lemlib::Chassis::turnToHeading(heading, timeoutMs, {.minSpeed = minSpeed, .earlyExitRange = FAR_TURN_EXIT_DEG});
    else chassis.lemlib::Chassis::turnToHeading(heading, timeoutMs);
    // early exit: ends the turn (HOLD stops it) once within FAR_TURN_EXIT_DEG, instead of waiting for it to settle
    pros::delay(10); // the turn's task starts
    while (chassis.isInMotion() && std::fabs(lemlib::angleError(heading, chassis.getPose().theta, false)) > exitDeg) {
        if (stopAsked()) break;
        pros::delay(10);
    }
    chassis.cancelMotion(); // (nothing to cancel if it already ended)
    chassis.waitUntilDone();
    std::printf("[auton t=%.1fs] %s: turn to %.1f, heading %.1f -> %.1f after %u ms\n", runS(), what, heading, before,
                chassis.getPose().theta, static_cast<unsigned>(pros::millis() - start));
    if (teachRun && !testStopped && ++teachTurns == teachStopAfterTurn) {
        testStopped = true; // every check after this ends the routine
        const lemlib::Pose at = chassis.getPose();
        std::printf("[auton] TEACH: stopped after turn %d (%s) at (%.2f, %.2f) heading %.1f. Push it by hand from "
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
    std::printf("[auton] %s to (%.2f, %.2f) along %.1f: %s after %u ms; ended (%.2f, %.2f) heading %.1f, %.2f in from "
                "the point, worst steering error %.1f deg, sensor %d mm\n",
                what, x, y, heading, why, static_cast<unsigned>(pros::millis() - start), end.x, end.y, end.theta,
                end.distance(to), worstOff, static_cast<int>(clawSensor.get_distance()));
    for (int k = 0; FAR_PRINT_TRACE && k < traceCount; k++)
        std::printf("[pin] %s t=%u ahead=%.2f side=%+.2f heading=%.1f\n", what, static_cast<unsigned>(trace[k].ms),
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
                std::printf("[auton t=%.1fs] %s: stalled at %u ms, right side pushed %u ms, heading %.1f -> %.1f\n",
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
    std::printf("[auton] %s, %.1f in easing %.1f -> %.1f: %s after %u ms; went %.2f in, ended (%.2f, %.2f) heading %.1f, "
                "worst heading error %.1f deg, sensor %d mm\n",
                what, inches, fromDeg, toDeg, why, static_cast<unsigned>(pros::millis() - start), end.distance(from),
                end.x, end.y, end.theta, worstOff, static_cast<int>(clawSensor.get_distance()));
    for (int n = 0; FAR_PRINT_TRACE && n < traceCount; n++)
        std::printf("[pin] %s t=%u left=%.2f want=%.1f heading=%.1f\n", what, static_cast<unsigned>(trace[n].ms),
                    trace[n].left, trace[n].want, trace[n].heading);
}
} // namespace

// After a grab at the third-pin spot: straight back (GOAL5_STRAIGHT_BACK_IN), then one turn to face the fifth goal,
// in one drive, so the robot turns clear of the wall and the drive to the goal is straight along that line, then stop the
// intake and turn to face the goal (2026-11-30: straight back before, and the turn there hit the wall)
// (The lift starting up at the start of this back-up was tried 2026-11-30 and taken out: too early. It lifts after
// the turn, in liftDrive)
// Both moves end early (GOAL5_BACK_EXIT_IN, GOAL5_TURN_EXIT_DEG) instead of waiting for LemLib to settle (200-500 ms
// each): the drive to the goal after it corrects what is left (2026-11-30)
// 0.5 (2026-11-30; 2 before): ending 2 in off the goal's line, then up to GOAL5_TURN_EXIT_DEG twisted, the drive into
// the goal curved to make it up and hit the goal at an angle, from -5 to +7 deg, so the pins were never centred
// back to 2 (2026-11-30; 0.5 was tried the same day): within an inch of its end point a backward drive to a point
// swings hard on any sideways error, and it spun the robot up to 116 deg while reversing (55-75 is right), scrubbing
// the wheels. The exact turn after it squares the robot up
constexpr float GOAL5_BACK_EXIT_IN = 2;
// (a straight 8 in back out of the match loader before the diagonal back-up was tried 2026-11-30 and taken out)
constexpr float GOAL5_TURN_EXIT_DEG = 4;
// stopIntake: stop motors 14/16 at the end of the back-up (pins 6-8). Pin 5 passes false: its intake runs the normal
// CLAW_INTAKE_AFTER_MS after the grab, stopped by liftDrive, as the other grabs' (2026-11-30)
// liftDeg >= 0: the lift starts up to that once the robot has backed LIFT_AFTER_BACK_IN, clear of the match loader
// (pin 5: the pin dragged along the floor and got knocked out while the lift waited for the turn; at once it might
// catch on the loader, 2026-11-30). Not while B's reset is still running
constexpr float LIFT_AFTER_BACK_IN = 8; // (4 before, 2026-11-30: lifting sooner shifts the weight up while the robot is still moving)
// The back-up is straight back, along the robot's heading, GOAL5_STRAIGHT_BACK_IN, and nothing else; then one turn to
// face the goal and the move there ending facing 270 (liftDrive's moveToPose) takes care of the way across to goal 2's
// line (2026-11-30). (Tried the same day and taken out: a 5 in straight part run on without stopping into a backward
// diagonal onto goal 2's line, x GOAL5_X + GOAL5_TURN_AT_IN: a backward drive to a point turns the robot as it goes,
// 55-116 deg, so there were two turns, and it scrubbed the wheels)
// 15 (2026-11-30): pin 8, grabbed 17.5 in deep in the loader, backed out only BACK4_IN (11) and its turn toward goal 2
// stuck after 64 deg near the loader (11 and 12 tried)
constexpr float GOAL5_STRAIGHT_BACK_IN = 15;
constexpr int GOAL5_STRAIGHT_BACK_TIMEOUT_MS = 1300;
// pins 5-7 sit less deep in the loader and turned clear after 11 in; only pin 8 needs GOAL5_STRAIGHT_BACK_IN (2026-11-30)
constexpr float GOAL5_STRAIGHT_BACK_SHORT_IN = 11;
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
            chassis.turnToHeading(goal5SideThetaNow, GOAL5_SIDE_TURN_TIMEOUT_MS,
                                  {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
            while (chassis.isInMotion() &&
                   std::fabs(lemlib::angleError(goal5SideThetaNow, chassis.getPose().theta, false)) >
                       GOAL5_FAST_TURN_EXIT_DEG &&
                   !stopAsked())
                pros::delay(10);
            chassis.cancelMotion();
            chassis.waitUntilDone();
        }
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD); // (COAST through the chained turn)
        goal5SideTurnSpot = chassis.getPose();
        std::printf("[auton t=%.1fs] to goal 2's side: from (%.1f, %.1f) heading %.1f, backed to (%.1f, %.1f) "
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
        std::printf("[auton t=%.1fs] back to goal 2: heading %.0f at the start, %.0f after backing straight, %.0f after "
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
    std::printf("[auton t=%.1fs] back to goal 2: heading %.0f at the start, %.0f after backing straight, %.0f after the "
                "turn (turned %+.0f), at (%.1f, %.1f) %.0f after the curve to the halfway spot\n", runS(), from.theta,
                hBack, hTurn1, hTurn1 - hBack, chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
}

// The point goal 2's drive in aims at: with GOAL5_SIDE_FACE, GOAL5_SIDE_IN + GOAL5_PAST_CONTACT_IN straight ahead
// along GOAL5_SIDE_THETA from where the turn ended (past where the goal stops the robot, so it ends on that stall), no
// final heading (theta NAN: a straight moveToPoint); otherwise (GOAL5_X, GOAL5_Y) facing GOAL5_DRIVE_THETA
// (2026-12-04) pins 5-8 drive in to this fixed point facing GOAL5_FIXED_THETA (the user's), instead of a point measured
// from wherever the turn ended. false = measured from the turn, as before
constexpr bool GOAL5_FIXED_POINT = true;
constexpr float GOAL5_FIXED_X = -31.7;
constexpr float GOAL5_FIXED_Y = 46.9;
constexpr float GOAL5_FIXED_THETA = 225;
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

// (2026-12-04) the drive in to goal 2 (pins 5-8) without the odometry: from the turn, straight forward GOAL5_IN_IN held
// on the heading it turned to (inertial sensor), lifting to liftDeg; the score starts when it gets there or stalls on
// the goal (as liftDrive's stall check), pushing gently on (GOAL5_IN_PUSH_POWER) until the claw opens. false = a
// LemLib drive to goal5Target() (liftDrive)
constexpr bool GOAL5_STRAIGHT_IN = true;
// TEMPORARY (2026-12-04): closeSide stops after pin 5's score and the drive back to the loader after it (the back-up off
// goal 2, the turn to 90, the drive to the loader), just before pin 6's grab: pins 6-9 and the end don't run. (It
// stopped after pin 5's turn toward goal 2, then after its score, before that.) false = the whole routine
constexpr bool STOP_AFTER_PIN5_TURN = false;
constexpr float GOAL5_IN_IN = 7;
constexpr int GOAL5_IN_POWER = 90;       // out of 127 (first guess)
constexpr int GOAL5_IN_PUSH_POWER = 30;  // while scoring
constexpr int GOAL5_IN_TIMEOUT_MS = 1500;
constexpr int GOAL5_IN_PUSH_MAX_MS = 1500;
constexpr float GOAL5_IN_KP = 3; // power per degree off (as the straight grabs, STRAIGHT_IN_KP)
namespace { // (the same unnamed namespace as its declaration before thirdPinCycle)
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
    std::printf("[auton t=%.1fs] %s: straight in %.1f in held on %.1f, %s at (%.1f, %.1f) heading %.1f, %lu ms\n",
                runS(), what, chassis.getPose().distance(from), heading, why, chassis.getPose().x, chassis.getPose().y,
                std::remainder(chassis.getPose().theta, 360.0f), static_cast<unsigned long>(pros::millis() - start));
    if (onLine)
        std::printf("[auton t=%.1fs] %s path, ms:(x,y) then deg clockwise of %.0f it points/aims (line x %.1f):%s\n",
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
} // namespace
void goal5StraightIn(double liftDeg, int liftPct, std::uint32_t closedAt, double floorDeg, int settleMs = 0) {
    straightInScore("goal 2", goal5SideThetaNow, GOAL5_IN_IN, GOAL5_IN_POWER, GOAL5_IN_POWER, 0, 0,
                    GOAL5_IN_TIMEOUT_MS, liftDeg, liftPct, closedAt, floorDeg, NAN, NAN, settleMs);
}

// L1's grab driving straight ahead without the odometry (pins 6-8, 2026-11-30): claw open, motors 14/16 intaking,
// both sides at STRAIGHT_IN_POWER, held on `heading` (90: straight at the pin) by the inertial sensor alone
// (STRAIGHT_IN_KP per degree off; holding the heading the curve left it on drove pins 7 and 8 in at 84.5 and 80.7,
// pointing left, and they missed), until the claw sensor sees the pin (CLAW_CATCH_MM, from PIN3_CATCH_AFTER_MS after the claw opens): the
// claw closes and the drive stops. Gives up after STRAIGHT_IN_MAX_MS. @return millis() when the claw closed
constexpr int STRAIGHT_IN_POWER = 110;     // out of 127, until the pin is near (60, then 80, before, 2026-11-30)
constexpr std::int32_t STRAIGHT_IN_SLOW_MM = 250; // the claw sensor sees the pin this close: slow down
constexpr int STRAIGHT_IN_SLOW_POWER = 45; // out of 127, for the last of it, so the catch doesn't shove the cup
// (2026-12-06) the top power for the drive-ins that come all the way back from goal 2 (pins 6 to 9, the ones given
// slowToX): at STRAIGHT_IN_POWER they covered 32.0 in in 1.13 s, 22.4 in 0.82 s, 31.9 in 1.03 s (27 to 31 in/s),
// "the early match load loading is fine, but later ones are wayy too fast". Costs about 0.3 to 0.4 s a trip.
// STRAIGHT_IN_POWER puts it back
constexpr int LOADER_RETURN_MAX_POWER = 80; // out of 127
// goal 2's grabs ease down from full power once the claw sensor sees the pin this close (straightInGrab's easeIn)
constexpr std::int32_t STRAIGHT_IN_EASE_FROM_MM = 500;
constexpr float STRAIGHT_IN_KP = 3;        // power per degree off the heading it started on
constexpr int STRAIGHT_IN_MAX_MS = 1500;
// and after at most this far (2026-11-30): it went 20-23 in once, pushing at the match loader, and the odometry
// drifted. 14 was too short: each pin taken leaves the next deeper in the loader, and pins 7 and 8 (caught at 16-18 in
// before) stopped at 14 short of them
constexpr float STRAIGHT_IN_MAX_IN = 19;
// (2026-12-06, "the drive into the loading zone is extra violent, it rams into things too fast") the long drive back
// from goal 2 (GOAL5_RETURN_STRAIGHT_TO_PIN, ~30 in at STRAIGHT_IN_POWER) slowed only once the claw sensor saw the
// pin, and the sensor sees it late when the robot comes in turned (the 12:36 run: started at 107.2, saw the pin at
// 94.6, then pushed on the loader until it timed out). It now slows by distance too: from LOADER_EASE_FROM_IN before
// where the last grab ended (slowToX; the robot faces 90, so +x is forward) the power comes down in a straight line
// to STRAIGHT_IN_SLOW_POWER by LOADER_EASE_TO_IN before it; the lower of this and the sensor's rule is sent. Costs
// about 0.2 s a trip (worked out, not timed: the grab now prints its ms). LOADER_EASE_FROM_IN = 0: off, as before
constexpr float LOADER_EASE_FROM_IN = 14;
constexpr float LOADER_EASE_TO_IN = 4;
// pin 9 grabs as pin 5 (2026-12-04): lift fully down, and the drive stops dead the moment the claw catches the pin.
// false = as pins 6-8 (lift at B's height, braked after the claw closes)
constexpr bool PIN9_AS_PIN5 = true;
constexpr float PIN9_GRAB_MAX_IN = 23; // pin 9, the deepest: pin 8 was caught 15-18 in in
// after pin 9's grab: a short backward curve PIN9_SIDESTEP_LEFT_IN over toward the wall, then straight back this far
// held on goal 1's heading, fast, then a turn to PIN9_END_THETA (2026-11-30)
constexpr float PIN9_SIDESTEP_BACK_IN = 8;
constexpr float PIN9_SIDESTEP_LEFT_IN = 3;
constexpr int PIN9_SIDESTEP_TIMEOUT_MS = 1000;
// the sidestep ends once this close to its point, still rolling, and the straight back takes over (2026-11-30: it
// waited for LemLib to settle there, and the turn to PIN9_END_THETA too; pin 9's ending took 3.4 s). The straight back
// holds the heading itself, so it corrects what's left
constexpr float PIN9_SIDESTEP_EXIT_IN = 2;
constexpr float PIN9_BACK_IN = 45; // (47 before, 2026-12-04: 2 in shorter)
constexpr int PIN9_BACK_POWER = 110;       // out of 127
constexpr int PIN9_BACK_SLOW_POWER = 45;   // for the last PIN9_BACK_SLOW_IN, to stop on 47
constexpr float PIN9_BACK_SLOW_IN = 6;
constexpr int PIN9_BACK_TIMEOUT_MS = 2500;
constexpr float PIN9_END_THETA = 0;           // then turn to face this
constexpr int PIN9_TURN_TIMEOUT_MS = 1300;
// after the wiggle at the end (2026-12-04): straight back END_BACK_IN held on END_BACK_THETA, turn to END_THETA, then
// to (END_X, END_Y) lifting to level 1 alliance height (AUTON_LEVEL1_DEG) and score pin 9 there. false = end at the wiggle
constexpr bool END_SCORE = true;
constexpr float END_BACK_IN = 10;
constexpr float END_BACK_THETA = 0;
constexpr int END_BACK_POWER = 127; // out of 127 (80 before, 2026-12-04: "make it faster")
constexpr int END_BACK_TIMEOUT_MS = 1500;
constexpr float END_THETA = 180;
constexpr int END_TURN_TIMEOUT_MS = 1300;
constexpr float END_X = -51; // 2 in to the robot's right facing 180 (-x) from -50, then 1 in back left (+x) (2026-12-04)
constexpr float END_Y = -11; // forward (facing 180): -3, -5, -7, then 4 in more (2026-12-04: -3 ended at y -1.4 to -2.0, short; -5 still short)
constexpr int END_DRIVE_TIMEOUT_MS = 3000;
// (2026-12-04, "make it faster") the drive there never slows below this (LemLib eased it down to a stop over the last
// part: 1.9-2.6 s for ~75 in); it ends POSE_EXIT_WITHIN_IN out and HOLD stops it. 0 = as before
constexpr float END_DRIVE_MIN_SPEED = 70; // out of 127 (first guess)
// (2026-12-04) the end drive without the odometry: after the turn to END_THETA, straight on held on END_THETA by the
// inertial sensor until it stalls on the goal (or after END_IN_MAX_IN), lifting to level 1 on the way, then the score.
// The drive to (END_X, END_Y) missed by ~16 in by then (the odometry, after pin 9's 60 in back-up: stalled on the goal
// at y 5.6 aiming at -11; END_Y had been moved -3, -5, -7, -11 to make up for it). false = to (END_X, END_Y)
constexpr bool END_STRAIGHT_IN = true;
// (2026-12-04) the end stops after the back-up and the turn to END_THETA: no drive to the last goal, no score (pin 9
// stays in the claw). true = drive there and score
constexpr bool END_DRIVE_AND_SCORE = true; // (false for one upload 2026-12-04, then "score once it stalls")
// (2026-12-04) instead: after the turn, straight forward END_FINAL_IN held on END_THETA (inertial sensor), no lift, no
// score. END_FINAL_POWER, END_FINAL_SLOW_POWER for the last END_FINAL_SLOW_IN, then HOLD. 0 = stop after the turn
constexpr float END_FINAL_IN = 35;
constexpr int END_FINAL_POWER = 100;       // out of 127 (first guess)
constexpr int END_FINAL_SLOW_POWER = 45;
constexpr float END_FINAL_SLOW_IN = 6;
constexpr int END_FINAL_TIMEOUT_MS = 2500;
constexpr float END_IN_MAX_IN = 35;        // the score starts here if it hasn't stalled first (55 before, 2026-12-04)
constexpr int END_IN_POWER = 100;          // out of 127 (first guess)
constexpr int END_IN_END_POWER = 60;       // eased down to over the last END_IN_EASE_IN of END_IN_MAX_IN
constexpr float END_IN_EASE_IN = 8; // (20 before, 2026-12-04: held 100 longer)
constexpr int END_IN_RAMP_PER_TICK = 6;    // 0 to 100 in ~0.17 s
constexpr int END_IN_TIMEOUT_MS = 3000;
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
    std::printf("[auton t=%.1fs] %s: straight in %.1f in held on %.1f (started at %.1f, ended at %.1f), %s, sensor "
                "%d mm\n", runS(), what, chassis.getPose().distance(from), heading,
                std::remainder(from.theta, 360.0f), std::remainder(chassis.getPose().theta, 360.0f), caught ? "caught the pin" : "timed out, closed anyway",
                static_cast<int>(mm));
    std::printf("[auton t=%.1fs] %s: heading when the sensor saw the pin %.1f, lowest %.1f, highest %.1f on the way in, "
                "y %.1f -> %.1f (steered to y %.1f)\n", runS(), what, seenTheta, lowTheta, highTheta, from.y,
                chassis.getPose().y, lineY);
    if (!std::isnan(slowToX))
        std::printf("[auton t=%.1fs] %s: slowed by distance from x %.1f, ended at x %.1f (the last grab ended at x %.1f), "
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
            std::printf("[auton t=%.1fs] off goal 2: backed %.1f of %.1f in in %lu ms, to (%.1f, %.1f) heading %.1f\n",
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
            std::printf("[auton t=%.1fs] back to the loader: turned to %.2f (target %.1f) at (%.1f, %.1f) (aimed at y "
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
        std::printf("[auton t=%.1fs] back from goal 2's side: at (%.1f, %.1f) heading %.1f before the grab (last grab "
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
        std::printf("[auton t=%.1fs] STOP_AFTER_PIN5_TURN: stopped after the drive back, before the grab, at (%.1f, %.1f) "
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

// TEST (2026-11-30): true = closeSide starts at pin 4's goal point and runs from pin 5's back-up on (place the robot
// there, as if it had just scored pin 4). false = the whole routine
constexpr bool TEST_FROM_PIN4_GOAL = false;
// 2026-11-30: true = closeSide stops right after pin 5's grab (and its wait); its score and pins 6-8 don't run
constexpr bool STOP_AFTER_PIN5_GRAB = false; // (true: the "pin 5 try" path below instead, 2026-11-30)
// and instead, after pin 5's grab, tries this way toward goal 2, then stops (2026-11-30)
constexpr float PIN5_TRY_BACK_IN = 20;
constexpr int PIN5_TRY_BACK_TIMEOUT_MS = 1500;
constexpr float PIN5_TRY_THETA = 225;
constexpr float PIN5_TRY_X = -30;
constexpr float PIN5_TRY_Y = 45;
constexpr int PIN5_TRY_TIMEOUT_MS = 2500;
// set by pin5Test() (Tests tab, "PIN5 TEST"): closeSide starts at pin 4's goal as above and runs pins 5-8 (it ended
// after pin 5's score until 2026-11-30)
bool pin5OnlyTest = false;
// where the test says the robot starts: pin 4's goal x, and the y where pin 4's score really ends, stalled against the
// goal (25.7-27.5 in the logs), not its point (GOAL4_Y, 22): with 22 every fixed point afterwards was about 4 in off
// (2026-11-30)
constexpr float TEST_START_Y = 26;
// PIN5 TEST's start (2026-12-02): x where pin 5's grab ends against the loader (touched at 3.3-6.8, backed off 1 in,
// in the logs). Goal 2's side approach is measured from wherever the grab ends, so this only matters for pin 9's ending
constexpr float PIN5_TEST_LOADER_X = 4;
// PIN5 TEST only (2026-12-02): pins 6-8 all score at pin 6's height (GOAL2_LIFT_DEG) and the lift doesn't go back up
// after pin 6's score: on the user's practice field a wall stands where the lift comes up higher. The full routine is
// not affected. false: pins 6-8 at their real heights in the test too
constexpr bool PIN5_TEST_LOW_LIFT = true;
// PIN5 TEST starts where pin 4's score should end (as TEST_FROM_PIN4_GOAL: pin 4's goal, facing 180) and runs pin 5's
// grab too (2026-12-04, to try pin 5's L1 grab). false = as before: started against the loader holding pin 5
constexpr bool PIN5_TEST_FROM_PIN4 = true;
// TEMPORARY: closeSide stops after pin 5's grab, holding it at the loader (2026-12-03, to measure points)
constexpr bool STOP_AT_PIN5 = false;

// (2026-12-06) A match's start made the same as a practice run's. The user: "the same issue that happened in the
// match before where we just immediately donk happened again. Is it a competition field thing? ... on practice field
// for the 12 times ... it never had that issue". No match can be captured, so this is from the code and the logs:
// - Every practice run starts with the lift zeroed on its bottom stop and HELD at 290 by its motors (the start-up
//   reset ran on all 16 boots in today's captures, and B leaves it there too), the claw closed, the rollers stopped.
// - Under field control the lift has no power while the robot waits, and with no power it sits lower: those boots
//   found it 126 to 272 above the bottom. The routine did not move it until PRELOAD_LIFT_DELAY_MS into the first
//   drive, after toggleB's turn: the preload rode that much lower than it ever has in practice.
// - If the program starts while field control holds the robot disabled, the start-up reset is skipped (controls.cpp):
//   the lift's zero is then its power-on spot, 126 to 272 too high, and so is the preload's lift (580 asked).
// - stopMechanisms() (main.cpp) does not stop the claw's rollers: a command left from driver control would start
//   again when the field enables the robot.
// So, before anything moves: rollers stopped, claw closed, and the lift brought up to START_LIFT_DEG if it is below
// it (never down: a practice run, already there, loses no time). With the lift never zeroed (macros::liftHomed), its
// zero is taken to be UNHOMED_ZERO_ABOVE_BOTTOM_DEG above the bottom, the mean of those boots, and the first lift
// is asked that much lower (startLiftReady returns it); the first B reset zeroes it properly
constexpr double START_LIFT_DEG = subsystems::CASCADE_LOAD + subsystems::DRIVER_B_EXTRA_DEG; // 290, where B leaves it
constexpr double UNHOMED_ZERO_ABOVE_BOTTOM_DEG = 190; // 15 boots on 2026-12-06 read 126 to 272, mean 191
constexpr double START_LIFT_NEAR_DEG = 15;
constexpr int START_LIFT_MAX_MS = 300;
// (2026-12-06, later) off: the match failure was the robot hung on the wall and then scoring early (the user), not
// the lift's height at the start, and the user wants nothing changed but the scoring control. Never run on the robot
constexpr bool START_LIFT_READY = false; // false = the start as before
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
    std::printf("[auton] start: lift read %.0f, %s; wanted %.0f, at %.0f after %lu ms; claw closed, rollers stopped\n",
                was, homed ? "zeroed on the bottom" : "NEVER ZEROED (started under field control): heights are a guess",
                want, cascade.get_position(), static_cast<unsigned long>(pros::millis() - t0));
    return zeroUp;
}

// Qual routine 2
void closeSide() {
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
    std::printf("[auton] heading creep standing still before this run: %+.3f deg/s (good: under 0.02)\n",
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
        std::printf("[auton] PIN5 TEST: starting against the loader holding pin 5, (%.1f, %.1f) facing %.0f\n",
                    PIN5_TEST_LOADER_X, PIN5_Y, PIN3_THETA);
    } else if (fromPin4) {
        pros::delay(20);
        chassis.setPose(GOAL4_X, TEST_START_Y, GOAL3_THETA); // twice: the odometry task can write over the first
        pros::delay(20);
        chassis.setPose(GOAL4_X, TEST_START_Y, GOAL3_THETA);
        std::printf("[auton] TEST: starting where pin 4's score ends (%.1f, %.1f) facing %.0f\n", GOAL4_X, TEST_START_Y,
                    GOAL3_THETA);
    }
    if (!fromPin4) { // (the whole routine up to pin 4's score; not indented, to keep the diff small)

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
        std::printf("[auton t=%.1fs] swing start: %lu ms, at (%.1f, %.1f) heading %.1f%s\n", runS(),
                    static_cast<unsigned long>(pros::millis() - swingStart), chassis.getPose().x, chassis.getPose().y,
                    chassis.getPose().theta,
                    chassis.getPose().theta > -START_SWING_DEG ? " (TIMED OUT short of it)" : "");
    }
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
    waitPoseThenScore(GOAL_X, GOAL_Y, GOAL_THETA);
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
        std::printf("[auton t=%.1fs] preload: pushed in %lu ms while scoring\n", runS(),
                    static_cast<unsigned long>(pros::millis() - pushStart));
    }
    finishScore(true); // waits the 0.3 s after letting go (no outtake in it) before backing away (2026-11-30)
    // B's reset on the way back, once clear of the goal (RESET_AFTER_BACK_IN), before the first pin's grab. It
    // carries on during the grab (it doesn't use the claw); the lift to the second goal waits for it (liftDrive)
    driveBack(BACK_IN, BACK_TIMEOUT_MS, [] { resetToAutonLoad(PIN12_LOAD_DEG); }, RESET_AFTER_BACK_IN);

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
    } // (end of the part TEST_FROM_PIN4_GOAL skips)

    // after the fourth pin's score: wait for the scoring motion to end completely (its outtake too) before backing
    // away: leaving straight away sometimes knocked the stack over (2026-11-27; a further 0.3 s wait was tried)
    // PIN5 TEST (2026-12-02): the robot starts against the loader holding pin 5, so its grab is skipped too
    std::uint32_t closed5At = pros::millis();
    if (!pin5FromLoader) { // (pin 5's grab; not indented, to keep the diff small)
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
        std::printf("[auton t=%.1fs] pin 5: backed from (%.1f, %.1f) heading %.1f %s (%.1f, %.1f), %.1f in away; at "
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
        std::printf("[auton t=%.1fs] pin 5: the turn to 90 had stopped at %.1f at (%.1f, %.1f): backed off %.1f in and "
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
    std::printf("[auton t=%.1fs] pin 5: from x %.1f, creeping from x %.1f, %s at x %.1f, backed off to x %.1f, sensor "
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
    } // (end of pin 5's grab, which PIN5 TEST skips)
    // 2026-11-30: everything after pin 5's grab (its score and pins 6-8) is off for now, STOP_AFTER_PIN5_GRAB; the
    // code below is unchanged and runs again when that is false
    if (STOP_AFTER_PIN5_GRAB) {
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
        std::printf("[auton t=%.1fs] pin 5 try: after backing (%.1f, %.1f) heading %.1f; after the turn heading %.1f; "
                    "ended at (%.1f, %.1f) heading %.1f (aimed at (%.1f, %.1f) heading %.1f)\n", runS(), afterBack.x,
                    afterBack.y, std::remainder(afterBack.theta, 360.0f), std::remainder(afterTurn.theta, 360.0f), end.x,
                    end.y, std::remainder(end.theta, 360.0f), PIN5_TRY_X, PIN5_TRY_Y, PIN5_TRY_THETA);
        return;
    }

    // TEMPORARY (2026-12-03): the full run stops here, holding pin 5 at the loader, to measure points from. false = on
    if (STOP_AT_PIN5 && !pin5OnlyTest) {
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        leftMotors.brake();
        rightMotors.brake();
        std::printf("[auton t=%.1fs] STOP_AT_PIN5: stopped at (%.2f, %.2f) heading %.2f\n", runS(),
                    chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);
        return;
    }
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
        std::printf("[auton t=%.1fs] pin 5: pushed in %lu ms more while the score finished\n", runS(),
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
    if (STOP_AFTER_PIN5_TURN) return; // (it stopped before pin 6's grab)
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
            const float gone = chassis.getPose().distance(from);
            if (gone >= PIN9_BACK_IN) break;
            const float off = lemlib::angleError(GOAL2_THETA, chassis.getPose().theta, false); // + = turn clockwise
            const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
            const int power = gone >= PIN9_BACK_IN - PIN9_BACK_SLOW_IN ? PIN9_BACK_SLOW_POWER : PIN9_BACK_POWER;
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
        std::printf("[auton t=%.1fs] pin 9: backed %.1f in to (%.1f, %.1f), heading %.1f\n", runS(),
                    chassis.getPose().distance(from), chassis.getPose().x, chassis.getPose().y,
                    std::remainder(chassis.getPose().theta, 360.0f));
    }

    // the end (2026-12-03): the same wiggle farSide does at its start, forward, back, forward
    // (2026-12-06, "add a back before this") back END_WIGGLE_FIRST_BACK_MS first: back, forward, back, forward.
    // 0 = no back first, as before
    {
        const int powers[] = {-WIGGLE_POWER, WIGGLE_POWER, -WIGGLE_POWER, WIGGLE_POWER};
        const int times[] = {END_WIGGLE_FIRST_BACK_MS, WIGGLE_MS, WIGGLE_MS, WIGGLE_LAST_MS};
        for (int i = 0; i < 4 && !stopAsked(); ++i) {
            if (times[i] <= 0) continue;
            leftMotors.move(powers[i]);
            rightMotors.move(powers[i]);
            pros::delay(times[i]);
        }
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        std::printf("[auton t=%.1fs] wiggle done\n", runS());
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
        std::printf("[auton t=%.1fs] end: backed %.1f in to (%.1f, %.1f), heading %.1f\n", runS(),
                    chassis.getPose().distance(from), chassis.getPose().x, chassis.getPose().y,
                    std::remainder(chassis.getPose().theta, 360.0f));
        if (!stopAsked()) {
            chassis.turnToHeading(END_THETA, END_TURN_TIMEOUT_MS);
            while (chassis.isInMotion() &&
                   std::fabs(lemlib::angleError(END_THETA, chassis.getPose().theta, false)) > FAST_TURN_EXIT_DEG &&
                   !stopAsked())
                pros::delay(10);
            chassis.cancelMotion();
            chassis.waitUntilDone();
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
                std::printf("[auton t=%.1fs] end: drove %.1f of %.1f in on %.1f\n", runS(),
                            chassis.getPose().distance(finalFrom), END_FINAL_IN, END_THETA);
            std::printf("[auton t=%.1fs] end: turned to %.1f at (%.1f, %.1f), done (END_DRIVE_AND_SCORE off)\n", runS(),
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
            std::printf("[auton t=%.1fs] end: scored at (%.1f, %.1f), heading %.1f\n", runS(), chassis.getPose().x,
                        chassis.getPose().y, std::remainder(chassis.getPose().theta, 360.0f));
        }
    }
}

// Tests tab, "PIN5 TEST": from pin 5's back-up out of the loader on (pin 5's score, pins 6-8, pin 9). Place the robot
// against the loader facing it, as at the end of pin 5's grab, pin 5 in the claw (2026-12-02; it started where pin
// 4's score ends before). Since 2026-12-04 (PIN5_TEST_FROM_PIN4) it starts where pin 4's score ends again, at pin 4's
// goal facing 180, and runs pin 5's grab too. Refuses under field control
void pin5Test() {
    if (pros::competition::is_connected()) {
        std::printf("[auton] PIN5 TEST refused: field control is connected\n");
        return;
    }
    pin5OnlyTest = true;
    closeSide();
    pin5OnlyTest = false;
}

// Qual routine 3, "farside" on the selector since 2026-12-06 ("67james" before; james67b() in the code until
// 2026-12-06) (the default)
// farSide (2026-12-06): the robot keeps driving in, held on theta at PRELOAD_PUSH_POWER, until the scoring motion is
// completely over (PRELOAD_PUSH_MAX_MS at most), as closeSide's preload. what: for the printout
constexpr bool FAR_PUSH_WHILE_SCORING = true; // false = the drive ends and HOLDs while the lift comes down, as before
// (2026-12-06, "make it drive forward more, keep on driving forward while scoring") farside's push is harder than
// closeSide's preload push (PRELOAD_PUSH_POWER, 40, which farside used until then)
// (2026-12-06, "make it keep pushing, just send it, drive it forward") full power, and it pushes FAR_PUSH_MIN_MS at
// least even when the score is over sooner (it ended with the score, 0.5 to 0.8 s), PRELOAD_PUSH_MAX_MS at most
constexpr int FAR_PUSH_MIN_MS = 1000;
constexpr int FAR_PUSH_POWER = 127; // (90 before, 60 before that) // out of 127 (60 first, 2026-12-06: "it doesn't push that much")
void farPushWhileScoring(const char* what, float theta) {
    if (!FAR_PUSH_WHILE_SCORING) return;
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
    std::printf("[auton t=%.1fs] %s: pushed in %lu ms while scoring, ended (%.2f, %.2f) heading %.1f\n", runS(), what,
                static_cast<unsigned long>(pros::millis() - pushStart), chassis.getPose().x, chassis.getPose().y,
                chassis.getPose().theta);
}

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

    // the wiggle: forward, back, forward again (the last one longer). (toggleA's 720 deg spin after it was tried
    // and taken out)
    const int powers[] = {WIGGLE_POWER, -WIGGLE_POWER, WIGGLE_POWER};
    const int times[] = {WIGGLE_MS, WIGGLE_BACK_MS, WIGGLE_LAST_MS};
    for (int i = 0; i < 3; ++i) {
        if (stopAsked()) return;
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
    if (teachPause("the wiggle")) return;

    // back off, then to the first goal lifting to 300 on the way, and score there
    driveBack(FAR_BACK_IN, FAR_BACK_TIMEOUT_MS);
    if (teachPause("the first back-off")) return;
    // scored the way closeSide scores its preload (2026-12-03): the drive starts, the lift follows LIFT_DELAY_MS into
    // it, and the score lets go with no outtake and waits its 0.3 s (scoreNoOuttake). (Was liftDrive: the lift up as
    // the drive started, and the score's outtake)
    chassis.moveToPose(FAR_GOAL1_X, FAR_GOAL1_Y, FAR_GOAL1_THETA, TO_FAR_GOAL1_TIMEOUT_MS, {.forwards = true});
    pros::delay(LIFT_DELAY_MS);
    cascade.move_absolute(FAR_GOAL1_LIFT_DEG, subsystems::rpm(LIFT_PERCENT));
    scoreNoOuttake = true;
    waitPoseThenScore(FAR_GOAL1_X, FAR_GOAL1_Y, FAR_GOAL1_THETA);
    farPushWhileScoring("preload", FAR_GOAL1_THETA);
    scoreNoOuttake = false;
    finishScore(true); // the full 0.3 s wait before backing off, as closeSide's first goal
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
        std::printf("[auton t=%.1fs] lift homing after the preload\n", runS());
    }
    if (teachPause("the drive to the goal and the score")) return;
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
        if (stopAsked()) return;
        const lemlib::Pose end = chassis.getPose();
        std::printf("[auton t=%.1fs] back off the goal to x %.1f: ended (%.2f, %.2f) heading %.1f after %u ms\n", runS(),
                    FAR_BACKOFF_X, end.x, end.y, end.theta, static_cast<unsigned>(pros::millis() - start));
    }
    const float sideRad = lemlib::degToRad(FAR_SIDE_THETA);
    const float runupX = FAR_SIDE_X - FAR_SIDE_RUNUP_IN * std::sin(sideRad);
    const float runupY = FAR_SIDE_Y - FAR_SIDE_RUNUP_IN * std::cos(sideRad);
    {
        const lemlib::Pose at = chassis.getPose();
        settleTurn("to the run-up", lemlib::radToDeg(std::atan2(runupX - at.x, runupY - at.y)), FAR_TURN1_TIMEOUT_MS);
        if (stopAsked()) return;
        const std::uint32_t start = pros::millis();
        chassis.moveToPoint(runupX, runupY, FAR_RUNUP_TIMEOUT_MS, {.forwards = true, .maxSpeed = FAR_RUNUP_MAX_SPEED});
        waitMoveWithin(runupX, runupY, FAR_LINEUP_EXIT_IN); // early exit (was LemLib's own 0.5 in)
        if (stopAsked()) return;
        const lemlib::Pose end = chassis.getPose();
        std::printf("[auton t=%.1fs] run-up point (%.2f, %.2f): ended (%.2f, %.2f) heading %.1f, %.2f in off, after %u ms\n", runS(),
                    runupX, runupY, end.x, end.y, end.theta, end.distance(lemlib::Pose(runupX, runupY)),
                    static_cast<unsigned>(pros::millis() - start));
    }
    settleTurn("along the wall", FAR_SIDE_TURN_THETA, FAR_TURN1_TIMEOUT_MS, 0, FAR_SIDE_TURN_CHAINED ? FAR_TURN_EXIT_DEG : -1);
    if (stopAsked()) return;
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
        if (stopAsked()) return;
        const lemlib::Pose end = chassis.getPose();
        std::printf("[auton t=%.1fs] drives in (%.2f, %.2f): ended (%.2f, %.2f) heading %.1f, %.2f in off, after %u ms\n", runS(),
                    FAR_IN_X, FAR_IN_Y, end.x, end.y, end.theta, end.distance(lemlib::Pose(FAR_IN_X, FAR_IN_Y)),
                    static_cast<unsigned>(pros::millis() - start));
    }
    if (FAR_STOP_AFTER_DRIVE_IN) { // (everything after the drive in is off for now, 2026-12-03)
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        std::printf("[auton t=%.1fs] STOP after the drive in (FAR_STOP_AFTER_DRIVE_IN)\n", runS());
        return;
    }
    // The claw CLOSES here, after the drive in, and stays closed through the turn and into the tunnel (asked for
    // on 2026-11-27 after the first run of this section, which went in with it open, L1's way). The scoring
    // motion left it open; that motion must be over first, or the two would fight over the claw
    while (macros::isRunning(macros::Macro::PlaceRelease) && !stopAsked()) pros::delay(10);
    if (stopAsked()) return;
    if (FAR_GRAB_TURN) {
        // (2026-12-03) from the drive in: one turn to FAR_GRAB_THETA, then the claw closes and it goes in and grabs
        // (the same slow drive as "drives a little", FAR_GRAB_IN at most). Replaces the pin-out turn and the turn
        // back to the tunnel below, which stay as they were with FAR_GRAB_TURN = false
        settleTurn("to the grab", FAR_GRAB_THETA, FAR_TURN1_TIMEOUT_MS);
        if (stopAsked()) return;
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
        std::printf("[auton t=%.1fs] gets the pin out, curving: turn to %.1f, heading %.1f -> %.1f, moved %.2f in, after %u ms; "
                    "extra power up to %d, backed off %d times\n", runS(),
                    target, startHeading, chassis.getPose().theta, chassis.getPose().distance(startPose),
                    static_cast<unsigned>(pros::millis() - start), topBoost, backs);
    }
    if (stopAsked()) return;
    settleTurn("back to the tunnel", FAR_OUT_THETA + FAR_BACK_TO_TUNNEL_EXTRA_DEG, FAR_BACK_TO_TUNNEL_TIMEOUT_MS,
               FAR_BACK_TO_TUNNEL_MIN_SPEED);
    if (stopAsked()) return;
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
        std::printf("[auton t=%.1fs] claw open for the last move (sensor %d mm)\n", runS(),
                    static_cast<int>(clawSensor.get_distance()));
    } else if (!l1Grab) {
    grabClose();
    closedAt = pros::millis();
    std::printf("[auton t=%.1fs] claw closed again, before the last move (sensor %d mm)\n", runS(),
                static_cast<int>(clawSensor.get_distance()));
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
            // closeSide's grab (L1's: grabPin, as its pins 1 and 2): claw open and intaking, a drive to the point
            // FAR_GRAB_IN straight ahead, the claw closing as soon as the sensor sees the pin (2026-12-03)
            const float rad = lemlib::degToRad(ahead);
            closedAt = grabPin(at.x + FAR_GRAB_IN * std::sin(rad), at.y + FAR_GRAB_IN * std::cos(rad), ahead,
                               POSE_EXIT_WITHIN_IN, PIN12_CATCH_AFTER_MS, true, TO_PIN_TIMEOUT_MS,
                               PIN12_CATCH_WITHIN_IN);
        } else
        easeDrive(FAR_GRAB_TURN ? "goes in" : "drives a little", FAR_GRAB_TURN ? FAR_GRAB_IN : at.distance(after),
                  ahead, ahead, FAR_LAST_DRIVE_MAX_MS, FAR_GOT_PIN_MM,
                  FAR_INTAKE_AFTER_MS, FAR_PUSH_RIGHT_ON_STALL);
        if (!l1Grab && FAR_LAST_GRAB_OPEN) { // the open-claw grab: close on it now (the intake stops with it)
            grabClose();
            closedAt = pros::millis();
            std::printf("[auton t=%.1fs] claw closed on the pin (sensor %d mm)\n", runS(),
                        static_cast<int>(clawSensor.get_distance()));
        }
        if (stopAsked()) return;
        if (FAR_AFTER_LEFT_TURN) settleTurn("turns", FAR_AFTER_THETA, FAR_AFTER_TURN_TIMEOUT_MS);
        if (stopAsked()) return;
    }
    // then back to FAR_BACK45_THETA: the left side forward and the right side backward at FAR_BACK45_POWER (a turn
    // clockwise on the spot), until the heading gets there or FAR_TURN1_TIMEOUT_MS is up. The intake keeps going
    if (FAR_UNSTICK_LIFT_DEG > 0) { // the lift up a little first, so the claw clears whatever it is caught on
        cascade.move_absolute(FAR_UNSTICK_LIFT_DEG, subsystems::rpm(100));
        if (FAR_UNSTICK_LIFT_WAIT_MS > 0) pros::delay(FAR_UNSTICK_LIFT_WAIT_MS);
        std::printf("[auton t=%.1fs] lift up to %.0f as it turns out (lift at %.0f)\n", runS(), FAR_UNSTICK_LIFT_DEG,
                    cascade.get_position());
    }
    if (FAR_LIFT_ON_TURN_OUT) { // the lift starts up to the scoring height as the turn out starts (2026-12-03)
        cascade.move_absolute(AUTON_LEVEL1_DEG, subsystems::rpm(LIFT_PERCENT));
        std::printf("[auton t=%.1fs] lift up to %.0f as it turns out, before backing off\n", runS(), AUTON_LEVEL1_DEG);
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
        std::printf("[auton t=%.1fs] back to %.0f, %s: heading %.1f -> %.1f after %u ms\n", runS(),
                    FAR_BACK45_THETA, FAR_BACK45_SWING ? "swing, left side locked" : "left forward / right back",
                    startHeading, chassis.getPose().theta, static_cast<unsigned>(pros::millis() - start));
    }
    if (stopAsked()) return;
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
        std::printf("[auton t=%.1fs] back %.0f in before the last goal: %u ms, ended (%.2f, %.2f) heading %.1f\n", runS(),
                    FAR_SCORE2_BACK_IN, static_cast<unsigned>(pros::millis() - backStart), end.x, end.y, end.theta);
    }
    if (FAR_STOP_AFTER_BACKOUT) {
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        std::printf("[auton t=%.1fs] STOP after the back-out (FAR_STOP_AFTER_BACKOUT)\n", runS());
        return;
    }
    if (stopAsked()) return;
    // the lift starts up now, during the turn, instead of at the start of the drive to the goal
    // (2026-12-03: closeSide's whole second score here, its fast turn and lifting during the drive, was tried for a
    // moment and taken out: the turn and lift stay as they were, only the score is softer, FAR_SCORE2_SOFT)
    cascade.move_absolute(AUTON_LEVEL1_DEG, subsystems::rpm(LIFT_PERCENT));
    {
        const lemlib::Pose at = chassis.getPose();
        settleTurn("to the goal", lemlib::radToDeg(std::atan2(FAR_SCORE2_X - at.x, FAR_SCORE2_Y - at.y)),
                   FAR_TURN1_TIMEOUT_MS);
    }
    if (stopAsked()) return;
    scoreSoft = FAR_SCORE2_SOFT;
    scoreStallWithinIn = FAR_SCORE2_STALL_WITHIN_IN; // (2026-12-06) a stall, or the drive's end, far out is not the goal
    // (2026-12-06, "before scoring just start driving forward at 127 min speed") the drive to the goal at
    // FAR_SCORE2_MIN_SPEED at least (0 = LemLib's own slow-down, as before)
    liftDrive(AUTON_LEVEL1_DEG, FAR_SCORE2_X, FAR_SCORE2_Y, FAR_SCORE2_THETA, TO_FAR_GOAL1_TIMEOUT_MS,
              closedAt, 127, LIFT_PERCENT, POSE_EXIT_WITHIN_IN, macros::NO_PLACE_FLOOR, SCORE_EARLY_IN, 0, 0, 0.6, 0,
              127, false, FAR_SCORE2_MIN_SPEED);
    scoreStallWithinIn = 0;
    farPushWhileScoring("first pin", FAR_SCORE2_THETA);
    scoreSoft = false;
    finishScore();

    // rest of the routine goes here
}


// simpleCloseSide (src/simpleCloseSide.cpp) checks Y in a test run through this
bool autonStopAsked() { return stopAsked(); }
