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

// --- james_67 numbers -------------------------------------------------------------------------------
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
// numbered teachStopAfterTurn, counting the turns the routine makes after it has scored. In 67james those are:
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
std::uint32_t straightInGrab(const char* what, float heading, float maxIn, bool easeIn = false);

namespace {
// when james_67 started: the [auton t=..s] stamps
std::uint32_t runStartMs = 0;
float runS() { return (pros::millis() - runStartMs) / 1000.0f; }
// true once Y has been pressed in a test run. Call it in every wait loop and after every step
bool stopAsked() {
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
// 67james wiggles first: forward, back, forward again at WIGGLE_POWER, WIGGLE_MS each, the last forward
// WIGGLE_LAST_MS so it comes back in (each part first has to stop the last one). Straight motor power, not a
// LemLib drive: a 5 in moveToPoint only got about 1.2 in in 0.8 s and the drive back then counted as already there
// (2026-11-26). Driving each part by distance (5 in, back 3, forward to 5) was tried and taken out
constexpr int WIGGLE_POWER = 100; // of 127
constexpr int WIGGLE_MS = 200;
constexpr int WIGGLE_LAST_MS = 400; // was 200, then 300
// 67james after the wiggle: straight back this far, then to its first goal lifting to J67_GOAL1_LIFT_DEG on the
// way, and score there
constexpr float J67_BACK_IN = 10;
constexpr int J67_BACK_TIMEOUT_MS = 1000;
constexpr float J67_GOAL1_X = 14.5; // 2 in forward of 12.5 (facing 90: forward is +x)
constexpr float J67_GOAL1_Y = -14.2;
constexpr float J67_GOAL1_THETA = 90;
constexpr double J67_GOAL1_LIFT_DEG = 300;
constexpr int TO_J67_GOAL1_TIMEOUT_MS = 2000;
// after the score: straight back this far (the back-up after the wiggle stays J67_BACK_IN)
constexpr float J67_SCORE_BACK_IN = 9; // was 10 (J67_BACK_IN), 11, then 8
// then turn on the spot to this heading, and L1's grab at the first pin (closes once there)
constexpr float J67_TURN1_THETA = 45; // was 45, 40, 37.5, 35, 40, then 35
constexpr int J67_TURN1_TIMEOUT_MS = 1300; // was 800: a turn that settles takes 0.8 to 1.0 s
// The pose with the claw on the wall pin, read off a Y-button mark with the robot pushed there by hand from the
// start position (2026-11-27: x 13.508, y -0.131, theta 30.903). Was 17, 0, 13 (and 13.8 before: "the odometry
// only got to about 10.5 there")
// SUPERSEDED the same day by the marks below (the first mark put it at 13.51, -0.13, 30.9; the second recording,
// 1.7 in away, is the one in use: see the note at J67_PIN1_X)
// The wall pin's poses, from Y-button marks 4, 6 and 7 of the second hand-pushed recording (2026-11-27, robot
// pushed from the start position; mark numbers as in james67b). All three are in the same recording, so they are
// right relative to each other; against the start position they are only as good as where the robot stood when
// the program was started
constexpr float J67_SIDE_X = 9.25;   // mark 4: alongside, facing along the wall, about to turn in
constexpr float J67_SIDE_Y = -2.54;
constexpr float J67_SIDE_THETA = 86.9;
// TAUGHT BY HAND, second teaching run (2026-11-27): see james67b for the four marks these come from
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
constexpr float J67_IN_X = 11.96; // 0.5 in further along the wall heading (86.9) than (11.46, -2.28), 2026-11-27
constexpr float J67_IN_Y = -2.25;
// where the push into the tunnel ends: mark 2 (sixth teaching run) and J67_TUNNEL_PAST_IN past it along the heading
constexpr float J67_MARK2_X = 13.47;
constexpr float J67_MARK2_Y = 0.18;
constexpr float J67_TUNNEL_PAST_IN = 0.4;
constexpr float J67_OUT_THETA = 29.8;  // mark 2's heading (fifth teaching run 29.8, sixth 28.4; was 38.1, then 33.5)
constexpr float J67_OUT_EXTRA_DEG = 15; // how much further left that turn swings before it comes back
constexpr float J67_PROOF_THETA = 14.8; // mark 4's heading: where the push ends
constexpr float J67_PUSH_IN = 4.3;     // the push from the turn to mark 4, through mark 3
constexpr float J67_HALF_TRACK_IN = 11.61f / 2; // half the drive's track width (robot-config.cpp)
constexpr float J67_KNOCK_THETA = 36.6; // mark 5's heading: the turn at mark 4 that knocks the other piece away
constexpr float J67_MOUTH_X = 11.31; // mark 6: at the mouth of the tunnel
constexpr float J67_MOUTH_Y = -0.90;
// WHERE THE PUSH INTO THE TUNNEL ENDS: mark 2 of the fourth teaching run, (12.13, 0.41) facing 38.1, plus
// J67_PUSH_EXTRA_IN further along that heading so that it cannot stop short (the wall stops it).
// Earlier values, each from a different recording: 13.46, 0.94, 29.3 (third teaching run); 11.80, -0.24, 31.3
// (hand-pushed from the start position); 13.51, -0.13, 30.9 (the first mark of all); 17, 0, 13; 13.8
// The push into the tunnel after the turn: straight ahead this far. Mark 2 is 2.1 in ahead of a turn made on the
// spot at J67_IN; the pose reads up to 0.75 in further back after that turn; and it must not stop short ("make
// sure we are not undershooting"), so 0.35 in more. The wall stops it if that is too far: it then gives up after
// J67_TUNNEL_PUSH_MAX_MS and the routine carries on
// the movement after the pin: where it ends (one Y mark, see james67b)
constexpr float J67_AFTER_X = 15.38; // 1 in to the robot's right (facing about 29) of (14.51, 3.36): it missed the pin to the left
constexpr float J67_AFTER_Y = 2.87;
constexpr float J67_AFTER_THETA = 9.3;
constexpr float J67_TUNNEL_PUSH_IN = 3.8; // mark 1 to mark 2 of the fifth teaching run is 3.4 in, plus 0.4 so it does not stop short (was 3.2)
constexpr int J67_TUNNEL_PUSH_MAX_MS = 1800;
// the last move's drive now starts from the turn back to the tunnel (the push before it is gone), several inches
// further back: it ran out of time even after the push (4.3 of 5.2 in in 1.95 s), so it gets longer
constexpr int J67_LAST_DRIVE_MAX_MS = 3500;
// after the last move: turn back to this heading, left side forward and right side backward
constexpr float J67_BACK45_THETA = 45;
constexpr int J67_BACK45_POWER = 90; // of 127, each side (was 50)
// then straight back this far, turn to face the first goal, and score there at alliance level 1 (500 deg)
constexpr float J67_SCORE2_BACK_IN = 15; // was 10
// the last score: 2 in to the robot's left of the first goal's point (facing 90: left is +y), same heading
constexpr float J67_SCORE2_X = J67_GOAL1_X;
constexpr float J67_SCORE2_Y = J67_GOAL1_Y + 2;
constexpr int J67_SCORE2_BACK_TIMEOUT_MS = 1400; // the 10 in back-ups get 1000
constexpr float J67_SCORE2_BACK_EXIT_IN = 3; // that back-up ends this close to its point (the others: 2 in)
constexpr float J67_PUSH_EXTRA_IN = 0.5;
constexpr float J67_PIN1_THETA = 38.1;
constexpr float J67_PIN1_X = 12.13f + J67_PUSH_EXTRA_IN * 0.6170f; // sin 38.1
constexpr float J67_PIN1_Y = 0.41f + J67_PUSH_EXTRA_IN * 0.7869f;  // cos 38.1
// the way from the goal to mark 4 (not shown by hand: a guess to be checked on the robot)
constexpr float J67_BACKOFF_X = 4.0;        // straight back off the goal to this x
// the back-off and the run-up drive end this close to their points (early exit; they waited for LemLib's 0.5 in).
// The turn and the drive in after them go to fixed headings and points, so the run-up need not be exact
constexpr float J67_LINEUP_EXIT_IN = 2;
// the drive in to J67_IN_* ends this close (tighter: the sweep into the tunnel starts from there)
constexpr float J67_DRIVE_IN_EXIT_IN = 1;
// every settleTurn ends once within this many degrees, instead of waiting until it has settled (it used to take
// 1.1 to 1.3 s for a big turn). It may coast a degree or two on
constexpr float J67_TURN_EXIT_DEG = 2;
constexpr float J67_SIDE_RUNUP_IN = 10;     // then to a point this far short of mark 4, on its line (was 6)
constexpr int J67_RUNUP_TIMEOUT_MS = 2000;
constexpr float J67_RUNUP_MAX_SPEED = 80;   // of 127
constexpr int J67_LINE_MAX_MS = 2500;       // each slow line drive gives up after this long
// the slow line drive's speed, motor rpm (120 rpm is about 13 in/s): top speed, the rpm it may have per inch still
// to go, its slowest, the time it takes to reach top speed, and how far short of the point it lets go
constexpr float J67_LINE_MAX_RPM = 100;    // was a flat 120 (J67_FORWARD_RPM), then 60 (too slow, 2026-11-27)
constexpr float J67_LINE_RPM_PER_IN = 60; // was 40
constexpr float J67_LINE_MIN_RPM = 60;     // was 24, then 32: both stalled short of the end with the intake pushing back; then 45
constexpr float J67_LINE_RAMP_MS = 250;
constexpr float J67_LINE_STOP_EARLY_IN = 0.15;
constexpr int J67_STOP_MS = 150;            // standing after each slow line drive, before the next move
// the line-up point is this far back from the pin along the pin's heading. 16.4 puts it at (5.1, -14.2), on the
// goal's own line, so backing off the goal straight reaches it
constexpr float J67_LINEUP_IN = 16.4;
constexpr int J67_LINEUP_TIMEOUT_MS = 1500;
// on the slow drive to the pin: steer at the pin until it is this close, then hold J67_PIN1_THETA
constexpr float J67_PIN_AIM_UNTIL_IN = 5;
// and give up this far past the distance it started from the pin (the wall stops it before that)
constexpr float J67_PIN_PAST_IN = 1;
// between the turn and the pin drive: straight forward this far at J67_FORWARD_RPM on the motors' own speed control
// (move_velocity, percent of the blue motors' 600 rpm), both sides the same, until odometry says it got there.
// Tried before: a 5 in LemLib drive (about 1.2 in in 0.8 s); 50% straight power then a step down to a slow speed
// (twitched at the switch); a ramp up, easing from 50% down to 20% and holding the heading with the inertial
// sensor (too fast); straight power under about 28 of 127 stalled
constexpr float J67_FORWARD_IN = 16; // was 5, 10, 8, 12, 16, then 18
constexpr int J67_FORWARD_RPM = 600 * 20 / 100; // 20%, about 13 in/s
// heading hold on that drive: each degree off J67_TURN1_THETA moves the two sides this many rpm apart (each way),
// up to J67_FORWARD_HOLD_MAX_RPM. 5 deg off is 50 rpm on a 120 rpm drive
constexpr float J67_FORWARD_HOLD_RPM_PER_DEG = 5; // was 6 (sat 4.4 deg off after a turn that had not settled), then 10 (wiggled)
// the drive to the pin follows a line: degrees to turn toward the line per inch off it, and the most it may turn
constexpr float J67_PIN_LINE_DEG_PER_IN = 3; // was 6
constexpr float J67_PIN_LINE_MAX_DEG = 5;    // was 8
// its trace: one sample per J67_TRACE_MS, at most J67_TRACE_MAX of them
constexpr std::uint32_t J67_TRACE_MS = 40;
constexpr int J67_TRACE_MAX = 60;
// print those traces after each slow drive (false: off, 2026-11-27: about 90 lines at the end of a drive took time
// over the cable and the terminal dropped some)
constexpr bool J67_PRINT_TRACE = false;
// the last move's drive moves on as soon as the claw sensor reads the pin this close (caught it read 16 to 27 mm; it
// already reads about 80 before the drive, so CLAW_CATCH_MM would end it at once)
constexpr std::int32_t J67_GOT_PIN_MM = 35;
// the intake comes on this long into that last drive, once the robot is moving, not before it: started before, it
// shoved the robot about 2 in backward against the pin every time (2026-11-27 traces)
constexpr int J67_INTAKE_AFTER_MS = 300;
// the turn that gets the pin out never reaches its heading (it stops about 6 deg short) and used to run out the
// whole J67_TURN1_TIMEOUT_MS every time
constexpr int J67_OUT_TURN_TIMEOUT_MS = 1200; // was 900 for the turn on the spot
// that turn: nearly on the spot, the right side forward and the left backward a touch slower, so the robot creeps
// forward about 0.1 in over the ~70 deg turn (forward per turn = half track x (R + L) / (R - L); with these about
// 0.12 in). (80 forward / 20 forward was tried: far too far forward)
constexpr int J67_SWEEP_RIGHT_POWER = 64;
constexpr int J67_SWEEP_LEFT_POWER = -62; // negative: backward
constexpr float J67_FORWARD_HOLD_MAX_RPM = 70; // was 60, then 40 (the last drive was pushed 20 deg left with it maxed out, 2026-11-27)
// after the drive (L1's grab running): grab, then turn to J67_TURN3_THETA
// the nudge after the drive, before the grab: only the right side drives forward (the left holds), at
// J67_NUDGE_POWER for J67_NUDGE_MS, which swings the robot to the left. (Stopping once the heading had dropped
// 5 deg was tried first: 40 of 127 turned it 1 deg in 0.5 s, 90 swung 5 deg in 0.22 s)
// the swing onto the pin after the forward drive: left side held, right side forward, to this heading. 45 (the
// forward drive's heading) minus about 10, the average of what the timed nudge did. TUNE THIS on the robot:
// lower = the right side goes further round
// 35 was the first guess. A photo of a miss (2026-11-27) shows the robot about 35 to 40 deg off square to the wall
// with its LEFT arm on the wall and the pin just inside that arm, so squaring up means turning to about 5 to 13
// (the pose drive that was tried earlier used 13)
constexpr float J67_SWING_THETA = 10;
constexpr int J67_SWING_TIMEOUT_MS = 1500; // about 35 deg with one side
constexpr float J67_SWING_MAX_SPEED = 64; // of 127, the nudge's old power
// (the timed nudge these replace; kept for the record)
constexpr int J67_NUDGE_POWER = 64; // of 127: 50%
constexpr int J67_NUDGE_MS = 1000;
constexpr float J67_TURN3_THETA = 40; // was 45
constexpr int J67_TURN3_TIMEOUT_MS = 1500; // was 800 for the turn on the spot
constexpr int J67_TURN3_POWER = 64; // of 127: 50%, the right side only (backward)
constexpr int J67_FORWARD_MAX_MS = 4500; // 9 in at 3.2 in/s is about 2.8 s; was 3500; // 2500 ran out at 28 power (17.4 of 18 in); // was 2000 before the longer slow part; 600 (for 5 in), 1000 (for 10), 1200 (for 12), 1500 (16 at 80)

// first goal: drive here, lifting on the way, and score
constexpr float GOAL_X = -13.27;
constexpr float GOAL_Y = 20.6;
constexpr float GOAL_THETA = 0;
constexpr int TO_GOAL_TIMEOUT_MS = 2000; // was 3000
// lift height on the way to the goal, motor degrees (tried: level 1, 440; half of level 1, 220)
constexpr double TO_GOAL_LIFT_DEG = 300;
constexpr int LIFT_DELAY_MS = 500; // the lift starts this long into the drive (was 100)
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
constexpr float GOAL2_X = -7.3; // 2 in right (+x) of -9.3 (was -13.3, then 4 in forward to -9.3)
constexpr float GOAL2_Y = 24.5; // 2 in to the robot's left (facing 90 deg: left is +y) of 22.5 (tried 23.5, 21.5, 22.5)
constexpr float GOAL2_THETA = 90;
constexpr int TO_GOAL2_TIMEOUT_MS = 2000; // was 3000
// levels 1-3 alliance as the autons score them: R2's own heights again, 550, 750, 950 (2026-12-01: they were kept at
// 500, 700, 900 for the autons for a few hours while R2's went up 50 for the driver, then the autons moved up too)
constexpr double AUTON_LEVEL1_DEG = subsystems::CASCADE_ALLIANCE[0];
constexpr double AUTON_LEVEL2_DEG = subsystems::CASCADE_ALLIANCE[1];
constexpr double AUTON_LEVEL3_DEG = subsystems::CASCADE_ALLIANCE[2];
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
constexpr float GOAL3_Y = 26; // (facing 180: forward is -y). Tried 24, 22, 20, 28.9, 23.9, 20.9, 17.9
constexpr float GOAL3_THETA = 180;
constexpr int TO_GOAL3_TIMEOUT_MS = 2000; // was 3000
constexpr double GOAL3_LIFT_DEG = AUTON_LEVEL2_DEG; // second pin's score: level 2 alliance, 750 (700 to 2026-12-01; 640 was level 2)

// after the third goal: B's reset (lift to the bottom and re-zeroed, roller homed) while driving straight to the
// third pin. (Backing up to -7, 46 facing 180 first was tried and taken out.) Before that drive, straight back
// this far (+y: the robot faces 180 there)
constexpr float BACK3_IN = 25; // was 20; 30 tried and taken back
// pin 5's back-up off pin 4's goal (facing 180: backing goes +y, the robot's left once it faces 90): it went 1-2 in
// too far left of pin 5, so this much less (2026-11-30)
// 24.25 (2026-11-30; 23.5 and 22.75 tried the same day)
constexpr float PIN5_BACK3_IN = BACK3_IN - 0.75;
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
constexpr int PIN5_CREEP_POWER = 32;      // out of 127, about 25%
// and the drive in before the creep goes at most this fast (full speed, 127, before, 2026-11-30)
constexpr float PIN5_IN_MAX_SPEED = 90;
constexpr double PIN5_TOUCH_RPM = 40;     // motor rpm; creeping is about 150
constexpr int PIN5_TOUCH_MS = 50;
constexpr float PIN5_CREEP_MAX_IN = 8;
constexpr int PIN5_CREEP_MAX_MS = 2000;
constexpr float PIN5_BACK_OFF_IN = 1;
constexpr int PIN5_BACK_OFF_TIMEOUT_MS = 600;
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
constexpr float GOAL4_X = GOAL3_X;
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
constexpr float GOAL5_SIDE_BACK_IN = 34.6;
constexpr float GOAL5_SIDE_THETA = 90 + 121.6; // 211.6: the face is square to this
constexpr float GOAL5_SIDE_IN = 8.9;           // turn spot to where the goal stops the robot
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
// chained moves (everything there and back except the turn back to 90, 2026-12-02) end once this close to their point
constexpr float GOAL5_SIDE_CHAIN_EXIT_IN = 1.5;
// the drive back to the loader held on 90 gives up after this (about 25 in)
constexpr int GOAL5_SIDE_HELD_TIMEOUT_MS = 1500;
constexpr int GOAL5_SIDE_BACK_TIMEOUT_MS = 2000; // about 35 in
constexpr int GOAL5_SIDE_TURN_TIMEOUT_MS = 1300; // about 120 deg
// where the last grab ended and where the robot turned toward the goal (set by backOntoGoal5Line); the way back to the
// loader (wallPinCycle) returns to both
lemlib::Pose goal5SideGrabEnd(0, 0, 0), goal5SideTurnSpot(0, 0, 0);
// the line the grabs are driven along: y where pin 5's grab ended, the first of the run (NAN until then). The drive back
// to the loader steers onto it (2026-12-02: following each last grab's own line, the grabs walked 1.5 in to the right
// over the cycles and pins 7 and 8 were missed)
float goal5SideLineY = NAN;
// the drive back steers at a point this far ahead on that line (smaller: sharper), and at most this far off 90
// true (2026-12-02): the drive back to the loader is LemLib's move to a pose (onto the line and facing 90), handed over
// to the grab still rolling; false: the held drive below
// (true for one run, 2026-12-02: the grabs started on the line by the odometry, y 55.9-56.1, and pins 7 and 8 missed)
constexpr bool GOAL5_SIDE_RETURN_POSE = false;
// (held drive) steer onto the line at all (false: hold 90 all the way, 2026-12-02)
// (false for one run, 2026-12-02: held on 90 alone the grabs walked 2 in right a cycle) true again the same day, with
// GOAL5_SIDE_HELD_KP and a smaller lean so 90 is held harder
constexpr bool GOAL5_SIDE_STEER_TO_LINE = true;
// the held drive's own heading gain, power per degree off (STRAIGHT_IN_KP, 3, before: the robot leaned onto the line
// and reached the grab still 4-6 deg off), and its largest steering power
constexpr float GOAL5_SIDE_HELD_KP = 7;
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
// pins 4 and 8 (one pin higher on the stack): the same, higher (2026-11-29; 300 was used first)
constexpr double STACK_PLACE_FLOOR_HIGH_DEG = 500;
// the fifth goal's drive has no early exit: ending 2 in out, it stopped at about -31.5 every time, short of -33
// (2026-11-29)
constexpr float GOAL5_EXIT_WITHIN_IN = 0;

// the lowest the next scoring motion may drive the lift (startScore passes it on)
double scoreFloorDeg = macros::NO_PLACE_FLOOR;
// TEMPORARY, for testing on the practice field (2026-12-03): every score in the autons lifts at most to pin 6's height
// (GOAL2_LIFT_DEG, 550): higher, the lift hits a wall that stands on that field. A capped score lets go with no floor.
// false = the real heights (false again 2026-12-03, after the test runs)
constexpr bool TEST_LIFT_CAP_ON = false;
double testLiftCap(double deg) { return TEST_LIFT_CAP_ON ? std::min(deg, GOAL2_LIFT_DEG) : deg; }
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
void finishScore(bool waitOuttake = false) {
    while (macros::isBusy() && (waitOuttake || !subsystems::clawOpen()) && !stopAsked()) pros::delay(10);
}

// Start R1's motion in the macro task (finishScore() waits for it). Motors 14/16 stop here: the motion owns them
// from now on (it outtakes with them once the claw opens), so nothing else may drive them until it is over
void startScore() {
    xMotors.brake();
    // the lift goes down at this speed in the auton, the same as driver control's R1 (2026-11-29; 100 was used before)
    macros::setPlaceDownPercent(scoreSoft ? SOFT_PLACE_DOWN_PCT : AUTON_PLACE_DOWN_PCT);
    // (2026-11-30) no outtake on any score now: tried in driver control, it did nothing. The preload and pin 5
    // (scoreNoOuttake) keep the 0.3 s wait after letting go; every other score ends as soon as the claw opens
    // (SCORE_AFTER_MS), so the robot backs off at once. (Before: 100%, 40% for scoreSoft, 0.3 s each.)
    // SOFT_PLACE_OUTTAKE_PCT is kept for if it comes back
    (void)SOFT_PLACE_OUTTAKE_PCT;
    macros::setPlaceOuttakePercent(0);
    macros::setPlaceAfterMs(scoreNoOuttake ? NO_OUTTAKE_WAIT_MS : SCORE_AFTER_MS);
    macros::setPlaceFloorDeg(scoreFloorDeg);
    macros::setPlaceClassic(scoreClassic);
    macros::request(macros::Macro::PlaceRelease, true);
}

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
        stillMs = still && pros::millis() - driveStart >= SCORE_STALL_IGNORE_MS ? stillMs + 10 : 0;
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
                           now.distance(then) < SCORE_STUCK_MOVE_IN && now.distance(goal) <= SCORE_STUCK_WITHIN_IN;
        if (stillMs >= SCORE_STALL_MS || stuck) {
            // stallEndsDrive (goal 2, 2026-12-01): a stall here only ends the drive; the push on (pushOnIn) always
            // follows and scores on its own stall, against the goal itself. The robot slowing to a stop at the point
            // counted as a stall and scored there: pins 7 and 8 stopped where the odometry put the goal (-34.7 and
            // -33.9 in x, as pins 5 and 6) but short of it, the odometry having drifted by then, and missed
            if (stallEndsDrive) {
                driveStalled = true;
                std::printf("[auton t=%.1fs] stalled %.1f in from the goal at (%.1f, %.1f), %lu ms in: pushing on\n",
                            runS(), chassis.getPose().distance(goal), chassis.getPose().x, chassis.getPose().y,
                            static_cast<unsigned long>(pros::millis() - driveStart));
                chassis.cancelMotion();
                return;
            }
            if (stallWaitMs > 0) pros::delay(stallWaitMs); // the drive keeps pushing meanwhile
            startScore();
            started = true;
            std::printf("[auton t=%.1fs] scoring started %.1f in from the goal: stalled at (%.1f, %.1f), %lu ms in\n", runS(),
                        chassis.getPose().distance(goal), chassis.getPose().x, chassis.getPose().y,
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
                    std::printf("[auton t=%.1fs] scoring started after pushing on %.1f in: stalled at (%.1f, %.1f)\n",
                                runS(), chassis.getPose().distance(from), chassis.getPose().x, chassis.getPose().y);
                }
            }
            pros::delay(10);
        }
        chassis.waitUntilDone();
        if (!started)
            std::printf("[auton t=%.1fs] pushed on %.1f in without a stall: scoring there\n", runS(),
                        chassis.getPose().distance(from));
    }
    if (!started && !stopAsked()) startScore(); // not after a Y stop in a test run
}

// straight back `inches`, opposite to the way the robot faces now. Waits. `once` (if given) runs once, when the
// robot has backed `onceAfterIn` (or at the end, if the drive stopped short of that)
constexpr float BACK_FAST_FROM_IN = 5;
constexpr float BACK_MIN_SPEED = 70; // out of 127 (50 before, 2026-11-30)
bool fastBackups = false; // james_67 only (set while it runs); 67james's back-ups stay as they were
// minSpeed: the speed a long back-up keeps to its end (BACK_MIN_SPEED unless given)
void driveBack(float inches, int timeoutMs, const std::function<void()>& once = nullptr, float onceAfterIn = 0,
               float exitWithin = BACK_EXIT_WITHIN_IN, float minSpeed = BACK_MIN_SPEED) {
    const lemlib::Pose now = chassis.getPose();
    const float heading = lemlib::degToRad(now.theta);
    const lemlib::Pose target(now.x - inches * std::sin(heading), now.y - inches * std::cos(heading));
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
constexpr bool PIN_ANCHOR_ON = false;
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
        caught = true;
        caughtAtIn = away;
        lastCatch = {true, chassis.getPose(), static_cast<int>(clawSensor.get_distance())};
        subsystems::setClaw(false);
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
        subsystems::setClaw(false);
        closedAt = pros::millis();
    }
    std::printf("[auton t=%.1fs] pin (%.1f, %.1f): claw closed (%s, sensor %d mm, %.1f in from the point; early "
                "catch %.1f in out)\n", runS(), x, y, caught ? "caught on the way" : waited < PIN_CATCH_WAIT_MS ? "caught" : "timed out",
                static_cast<int>(clawSensor.get_distance()), chassis.getPose().distance(pin), caughtAtIn);
    return closedAt;
}

// With the claw closed the sensor reads about 80 mm with nothing in it (CLAW_CATCH_MM, 100, saw a pin at once), and
// 16-27 mm with a pin in (the same as J67_GOT_PIN_MM, 67james's closed-claw drive, 2026-11-27/29)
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

// after a grab: lift to `liftDeg` while driving to the goal (x, y, theta), scoring on the way in (finishScore()
// after it). Motors 14/16 keep
// intaking CLAW_INTAKE_AFTER_MS after the grab (`closedAt`, from grabPin), as L1 does, during the drive
// lead: the moveToPose's lead (LemLib's default 0.6; goal 2 uses GOAL5_LEAD)
void liftDrive(double liftDeg, float x, float y, float theta, int timeoutMs, std::uint32_t closedAt,
               float maxSpeed = 127, int liftPercent = LIFT_PERCENT, float exitWithin = POSE_EXIT_WITHIN_IN,
               double placeFloorDeg = macros::NO_PLACE_FLOOR, float earlyIn = SCORE_EARLY_IN, int stallWaitMs = 0,
               float pushOnIn = 0, float lead = 0.6, float slowWithinIn = 0, float slowSpeed = 127,
               bool stallEndsDrive = false) {
    if (testLiftCap(liftDeg) < liftDeg) placeFloorDeg = macros::NO_PLACE_FLOOR; // (TEST_LIFT_CAP_ON)
    liftDeg = testLiftCap(liftDeg);
    scoreFloorDeg = placeFloorDeg;
    // B's reset must be over before lifting, or the two fight over the lift (normally long over by now)
    while (macros::isRunning(macros::Macro::ResetAll)) pros::delay(10);
    cascade.move_absolute(liftDeg, subsystems::rpm(liftPercent));
    // theta NAN: a plain drive to the point (moveToPoint), no final heading to curve round to (goal 2, 2026-11-30)
    if (std::isnan(theta)) chassis.moveToPoint(x, y, timeoutMs, {.forwards = true, .maxSpeed = maxSpeed});
    else chassis.moveToPose(x, y, theta, timeoutMs, {.forwards = true, .lead = lead, .maxSpeed = maxSpeed});
    // slowWithinIn > 0: once that close to the point, the same drive again at slowSpeed (LemLib can't change a drive's
    // speed part way: cancelled and started again, coasting through the ~10 ms between) (pin 4, 2026-11-30)
    if (slowWithinIn > 0) {
        const lemlib::Pose goal(x, y);
        while (chassis.isInMotion() && chassis.getPose().distance(goal) > slowWithinIn && !stopAsked()) {
            if (pros::millis() - closedAt >= subsystems::CLAW_INTAKE_AFTER_MS) xMotors.brake();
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
        if (pros::millis() - closedAt >= subsystems::CLAW_INTAKE_AFTER_MS) xMotors.brake();
    }, exitWithin, earlyIn, stallWaitMs, pushOnIn, stallEndsDrive);
    scoreFloorDeg = macros::NO_PLACE_FLOOR; // (startScore has already passed it on)
    // (if scoring started before the 2 s were up, startScore() stopped the intake: the outtake comes next anyway)
}

// turnToPoint that ends once within FAST_TURN_EXIT_DEG of facing (x, y), instead of waiting for LemLib to settle
// (200-500 ms): for turns followed by a move to a pose, which corrects the rest (pins 1-4's turns to their goals,
// 2026-11-30)
constexpr float FAST_TURN_EXIT_DEG = 3;
void turnToPointFast(float x, float y, int timeoutMs) {
    chassis.turnToPoint(x, y, timeoutMs);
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
// B's reset, its lift staying on the bottom this once (setResetLiftDeg is for the next reset only)
void resetWithLiftDown() {
    if (LIFT_DOWN_WHILE_DRIVING) macros::setResetLiftDeg(subsystems::CASCADE_MIN);
    macros::request(macros::Macro::ResetAll, true);
}
// As a grab's drive in starts: the lift up to the loading height. Waits for B's reset first: it zeroes the lift where
// it stops going down, so a move sent to the lift during it would be zeroed in the wrong place. Normally long over
// by now (it starts part way through the back-up, and a turn comes between)
void liftToLoad() {
    if (!LIFT_DOWN_WHILE_DRIVING) return;
    while (macros::isRunning(macros::Macro::ResetAll) && !stopAsked()) pros::delay(10);
    if (!stopAsked()) cascade.move_absolute(subsystems::CASCADE_LOAD, subsystems::rpm(100));
}

// From just after scoring at the third goal: back away (B's reset once clear of the goal), then turn to face the
// third pin. The scoring motion is completely over first (its outtake too): starting a macro cancels the one
// running. B carries on in the macro task during the next drive
// backIn: how far back (pin 5's is less, PIN5_BACK3_IN)
void backUpAndTurn(float backIn = BACK3_IN) {
    while (macros::isBusy()) pros::delay(10);
    driveBack(backIn, BACK3_TIMEOUT_MS, [] { resetWithLiftDown(); }, RESET_AFTER_BACK3_IN);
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
void thirdPinCycle(double liftDeg, double floorDeg, float pinX, float pinY, float goalX, float goalY,
                   float maxSpeed = 127, bool allTheWay = false, float earlyIn = SCORE_EARLY_IN,
                   int stallWaitMs = 0, float pushOnIn = 0, float slowWithinIn = 0, float slowSpeed = 127) {
    // B's reset once clear of the goal (RESET_AFTER_BACK_IN). The scoring motion is completely over first (its
    // outtake too): starting a macro cancels the one running. B carries on in the macro task during the drive to
    // the pin
    backUpAndTurn();

    // the pin: the same straight drive in as pins 6-8 (straightInGrab: held on 90 by the inertial sensor, fast, then
    // gentle once the claw sensor sees the pin, L1's grab), 2026-11-30. (Before: a drive to the point straight ahead
    // along 90, straightAheadTo, PIN_SEARCH_PAST_IN past it, half speed for the last 3 in, grabPin. L2's grab, as for
    // pin 5, was tried here and on pins 6-8 2026-11-29 and taken out.) The reset may still be running: it uses the
    // lift and roller, the grab doesn't
    (void)pinX;
    (void)pinY;
    const std::uint32_t closedAt = straightInGrab("pin 3/4", PIN3_THETA, PIN34_GRAB_MAX_IN);
    anchorOnPin("pin 3/4");
    // back away from the pin (motors 14/16 keep intaking their 2 s after the grab, as L1; liftDrive stops them)
    driveBack(BACK4_IN, BACK4_TIMEOUT_MS);

    // back to the third goal's point, lifting on the way, and score there (scoring starts SCORE_EARLY_IN out, as
    // at the other goals). B's reset is long over by now; wait for it if not, so it doesn't fight the lift
    while (macros::isRunning(macros::Macro::ResetAll)) pros::delay(10);
    turnToPointFast(goalX, goalY, RETURN_TURN_TIMEOUT_MS); // ends within 3 deg, not settled (2026-11-30)
    liftDrive(liftDeg, goalX, goalY, GOAL3_THETA, RETURN_TO_GOAL3_TIMEOUT_MS, closedAt, maxSpeed, LIFT_PERCENT,
              allTheWay ? ALL_THE_WAY_EXIT_IN : POSE_EXIT_WITHIN_IN, floorDeg, earlyIn, stallWaitMs,
              pushOnIn, 0.6, slowWithinIn, slowSpeed);
    finishScore();
}

// a check after a step: true = Y was pressed in a test run, end the routine here (the name is kept from when this
// paused after every movement)
bool teachPause(const char*) { return stopAsked(); }

// ---- slow, exact moves for the wall pin (67james) ------------------------------------------------------------------
// A turn on the spot with LemLib's own turn, not the team's wrapper: the wrapper gives a turn under SMALL_TURN_DEG a
// minimum speed, and LemLib then ends that turn the moment it crosses the target, still spinning. Without it the
// turn settles before it ends. Waits, and prints what it did
void settleTurn(const char* what, float heading, int timeoutMs) {
    const float before = chassis.getPose().theta;
    const std::uint32_t start = pros::millis();
    if (stopAsked()) return;
    chassis.lemlib::Chassis::turnToHeading(heading, timeoutMs);
    // early exit: ends the turn (HOLD stops it) once within J67_TURN_EXIT_DEG, instead of waiting for it to settle
    pros::delay(10); // the turn's task starts
    while (chassis.isInMotion() && std::fabs(lemlib::angleError(heading, chassis.getPose().theta, false)) > J67_TURN_EXIT_DEG) {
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
// J67_FORWARD_RPM on the motors' own speed control; the heading wanted is `heading`, turned toward the line by
// J67_PIN_LINE_DEG_PER_IN for every inch the robot is to one side of it. HOLD stops it. Prints where it ended and,
// after that, a trace of the drive (one [pin] line per J67_TRACE_MS)
void lineDrive(const char* what, float x, float y, float heading, int maxMs, bool stopOnPin) {
    const float rad = lemlib::degToRad(heading);
    const lemlib::Pose to(x, y);
    struct Sample { std::uint16_t ms; float ahead, side, heading; };
    static Sample trace[J67_TRACE_MAX];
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
        if (ahead <= J67_LINE_STOP_EARLY_IN) { // HOLD takes about this far to stop it from the slow speed
            why = "reached the point";
            break;
        }
        const float want = heading - std::clamp(side * J67_PIN_LINE_DEG_PER_IN, -J67_PIN_LINE_MAX_DEG,
                                                J67_PIN_LINE_MAX_DEG);
        // off = heading minus the heading wanted, so a robot turned left of it (negative) gets more left side
        const float off = lemlib::angleError(now.theta, want, false);
        if (std::fabs(off) > std::fabs(worstOff)) worstOff = off;
        if (traceCount < J67_TRACE_MAX && pros::millis() - traceAt >= J67_TRACE_MS) {
            traceAt = pros::millis();
            trace[traceCount++] = {static_cast<std::uint16_t>(traceAt - start), ahead, side, now.theta};
        }
        // Speed: ramp up over J67_LINE_RAMP_MS, and slow down with the distance left, never under J67_LINE_MIN_RPM.
        // At a flat 120 rpm (2026-11-27) the left side started late, which swung the heading 22 deg left in the
        // first 0.3 s, and the robot ran 0.8 to 1.9 in past every point before HOLD stopped it. That, with the
        // steering fighting it, was the S-curve that knocked all three pieces over
        const float ramp = std::min(1.0f, static_cast<float>(pros::millis() - start) / J67_LINE_RAMP_MS);
        const float rpm = std::max(J67_LINE_MIN_RPM, std::min(J67_LINE_MAX_RPM * ramp, ahead * J67_LINE_RPM_PER_IN));
        // steering is scaled with the speed, so it cannot spin the robot round while it is barely moving
        const float steer = std::clamp(off * J67_FORWARD_HOLD_RPM_PER_DEG, -J67_FORWARD_HOLD_MAX_RPM,
                                       J67_FORWARD_HOLD_MAX_RPM) * (rpm / J67_LINE_MAX_RPM);
        leftMotors.move_velocity(rpm - steer);
        rightMotors.move_velocity(rpm + steer);
        pros::delay(10);
    }
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    pros::delay(J67_STOP_MS); // let it stop before the next move reads the pose
    const lemlib::Pose end = chassis.getPose();
    std::printf("[auton] %s to (%.2f, %.2f) along %.1f: %s after %u ms; ended (%.2f, %.2f) heading %.1f, %.2f in from "
                "the point, worst steering error %.1f deg, sensor %d mm\n",
                what, x, y, heading, why, static_cast<unsigned>(pros::millis() - start), end.x, end.y, end.theta,
                end.distance(to), worstOff, static_cast<int>(clawSensor.get_distance()));
    for (int k = 0; J67_PRINT_TRACE && k < traceCount; k++)
        std::printf("[pin] %s t=%u ahead=%.2f side=%+.2f heading=%.1f\n", what, static_cast<unsigned>(trace[k].ms),
                    trace[k].ahead, trace[k].side, trace[k].heading);
}

// Drive slowly forward `inches`, easing the heading round from `fromDeg` at the start to `toDeg` at the end (a
// gentle arc). Speed as lineDrive: ramped up, slowed with the distance left. The two sides are driven apart by
// what the turn itself needs (from the arc and J67_HALF_TRACK_IN) plus a correction for the heading error. HOLD
// stops it. Prints where it ended, then a trace (one [pin] line per J67_TRACE_MS: ms, inches left, heading wanted,
// heading)
void easeDrive(const char* what, float inches, float fromDeg, float toDeg, int maxMs, std::int32_t stopMm = 0,
               int intakeAfterMs = -1) {
    const lemlib::Pose from = chassis.getPose();
    const float radPerIn = lemlib::degToRad(toDeg - fromDeg) / inches;
    struct Sample { std::uint16_t ms; float left, want, heading; };
    static Sample trace[J67_TRACE_MAX];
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
        // the intake comes on this far into the drive, once the robot is already moving forward
        if (intakeAfterMs >= 0 && pros::millis() - start >= static_cast<std::uint32_t>(intakeAfterMs)) {
            xMotors.move_velocity(subsystems::rpm(100));
            intakeAfterMs = -1;
        }
        if (stopMm > 0) { // the claw sensor sees the pin this close: got it, move on
            const std::int32_t mm = clawSensor.get_distance();
            if (mm > 0 && mm <= stopMm) {
                why = "sensor saw the pin";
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
        if (left <= J67_LINE_STOP_EARLY_IN) {
            why = "went the distance";
            break;
        }
        const float want = fromDeg + (toDeg - fromDeg) * std::clamp(gone / inches, 0.0f, 1.0f);
        const float off = lemlib::angleError(now.theta, want, false); // heading minus the heading wanted
        if (std::fabs(off) > std::fabs(worstOff)) worstOff = off;
        if (traceCount < J67_TRACE_MAX && pros::millis() - traceAt >= J67_TRACE_MS) {
            traceAt = pros::millis();
            trace[traceCount++] = {static_cast<std::uint16_t>(traceAt - start), left, want, now.theta};
        }
        const float ramp = std::min(1.0f, static_cast<float>(pros::millis() - start) / J67_LINE_RAMP_MS);
        const float rpm = std::max(J67_LINE_MIN_RPM, std::min(J67_LINE_MAX_RPM * ramp, left * J67_LINE_RPM_PER_IN));
        // + steer turns left (the heading falls). The arc's own share: a heading falling radPerIn per inch needs
        // the sides this far apart at this speed
        const float arc = -radPerIn * J67_HALF_TRACK_IN * rpm;
        const float fix = std::clamp(off * J67_FORWARD_HOLD_RPM_PER_DEG, -J67_FORWARD_HOLD_MAX_RPM,
                                     J67_FORWARD_HOLD_MAX_RPM) * (rpm / J67_LINE_MAX_RPM);
        leftMotors.move_velocity(rpm - arc - fix);
        rightMotors.move_velocity(rpm + arc + fix);
        pros::delay(10);
    }
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    pros::delay(J67_STOP_MS);
    const lemlib::Pose end = chassis.getPose();
    std::printf("[auton] %s, %.1f in easing %.1f -> %.1f: %s after %u ms; went %.2f in, ended (%.2f, %.2f) heading %.1f, "
                "worst heading error %.1f deg, sensor %d mm\n",
                what, inches, fromDeg, toDeg, why, static_cast<unsigned>(pros::millis() - start), end.distance(from),
                end.x, end.y, end.theta, worstOff, static_cast<int>(clawSensor.get_distance()));
    for (int n = 0; J67_PRINT_TRACE && n < traceCount; n++)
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

void backOntoGoal5Line(bool stopIntake = true, double liftDeg = -1, float backIn = GOAL5_STRAIGHT_BACK_IN,
                       bool intakeStopsOnLift = true) {
    const lemlib::Pose from = chassis.getPose();
    bool lifted = liftDeg < 0;
    if (GOAL5_SIDE_FACE) {
        // (2026-12-02) straight back along 90 to the turn spot, lifting once LIFT_AFTER_BACK_IN out, then turn to
        // face the side face (GOAL5_SIDE_FACE's note). backIn is not used: the turn spot is measured from the grab
        goal5SideGrabEnd = from;
        if (std::isnan(goal5SideLineY)) goal5SideLineY = from.y;
        // on pin 5's line (goal5SideLineY), not the y this grab ended at (2026-12-03): with the grab's own y, a grab
        // ending 1.8 in off carried the whole next cycle 1.8 in off, and the drive back couldn't steer it out
        const lemlib::Pose spot(from.x - GOAL5_SIDE_BACK_IN, goal5SideLineY);
        goal5SideMove(spot.x, spot.y, NAN, false, GOAL5_SIDE_BACK_TIMEOUT_MS, [&] {
            if (!lifted && chassis.getPose().distance(from) >= LIFT_AFTER_BACK_IN &&
                !macros::isRunning(macros::Macro::ResetAll)) {
                cascade.move_absolute(testLiftCap(liftDeg), subsystems::rpm(LIFT_PERCENT));
                if (intakeStopsOnLift) xMotors.brake();
                lifted = true;
            }
        }, true); // chained (2026-12-02)
        if (!lifted && !stopAsked()) {
            while (macros::isRunning(macros::Macro::ResetAll) && !stopAsked()) pros::delay(10);
            cascade.move_absolute(testLiftCap(liftDeg), subsystems::rpm(LIFT_PERCENT));
            if (intakeStopsOnLift) xMotors.brake();
        }
        if (stopIntake) xMotors.brake();
        const lemlib::Pose atSpot = chassis.getPose();
        if (!stopAsked()) {
            // chained (2026-12-02): ends once within GOAL5_FAST_TURN_EXIT_DEG, and the drive in (a moveToPoint along
            // GOAL5_SIDE_THETA) steers the rest. (Settled, then an exact turn to within EXACT_TURN_DEG, was used the
            // same day: LemLib's turn was already within 0.5 deg, the exact turn only cost 80 ms)
            chassis.turnToHeading(GOAL5_SIDE_THETA, GOAL5_SIDE_TURN_TIMEOUT_MS,
                                  {.direction = lemlib::AngularDirection::CW_CLOCKWISE});
            while (chassis.isInMotion() &&
                   std::fabs(lemlib::angleError(GOAL5_SIDE_THETA, chassis.getPose().theta, false)) >
                       GOAL5_FAST_TURN_EXIT_DEG &&
                   !stopAsked())
                pros::delay(10);
            chassis.cancelMotion();
            chassis.waitUntilDone();
        }
        goal5SideTurnSpot = chassis.getPose();
        std::printf("[auton t=%.1fs] to goal 2's side: from (%.1f, %.1f) heading %.1f, backed to (%.1f, %.1f) "
                    "(spot (%.1f, %.1f)), heading %.1f after the turn\n", runS(), from.x, from.y, from.theta,
                    atSpot.x, atSpot.y, spot.x, spot.y, goal5SideTurnSpot.theta);
        return;
    }
    driveBack(backIn, GOAL5_STRAIGHT_BACK_TIMEOUT_MS, [&] {
        if (!lifted && !macros::isRunning(macros::Macro::ResetAll)) {
            cascade.move_absolute(testLiftCap(liftDeg), subsystems::rpm(LIFT_PERCENT));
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
lemlib::Pose goal5Target() {
    if (!GOAL5_SIDE_FACE) return lemlib::Pose(GOAL5_X, GOAL5_Y, GOAL5_DRIVE_THETA);
    const float h = lemlib::degToRad(GOAL5_SIDE_THETA);
    const float in = GOAL5_SIDE_IN + GOAL5_PAST_CONTACT_IN;
    return lemlib::Pose(goal5SideTurnSpot.x + in * std::sin(h), goal5SideTurnSpot.y + in * std::cos(h), NAN);
}

// L1's grab driving straight ahead without the odometry (pins 6-8, 2026-11-30): claw open, motors 14/16 intaking,
// both sides at STRAIGHT_IN_POWER, held on `heading` (90: straight at the pin) by the inertial sensor alone
// (STRAIGHT_IN_KP per degree off; holding the heading the curve left it on drove pins 7 and 8 in at 84.5 and 80.7,
// pointing left, and they missed), until the claw sensor sees the pin (CLAW_CATCH_MM, from PIN3_CATCH_AFTER_MS after the claw opens): the
// claw closes and the drive stops. Gives up after STRAIGHT_IN_MAX_MS. @return millis() when the claw closed
constexpr int STRAIGHT_IN_POWER = 110;     // out of 127, until the pin is near (60, then 80, before, 2026-11-30)
constexpr std::int32_t STRAIGHT_IN_SLOW_MM = 250; // the claw sensor sees the pin this close: slow down
constexpr int STRAIGHT_IN_SLOW_POWER = 45; // out of 127, for the last of it, so the catch doesn't shove the cup
// goal 2's grabs ease down from full power once the claw sensor sees the pin this close (straightInGrab's easeIn)
constexpr std::int32_t STRAIGHT_IN_EASE_FROM_MM = 500;
constexpr float STRAIGHT_IN_KP = 3;        // power per degree off the heading it started on
constexpr int STRAIGHT_IN_MAX_MS = 1500;
// and after at most this far (2026-11-30): it went 20-23 in once, pushing at the match loader, and the odometry
// drifted. 14 was too short: each pin taken leaves the next deeper in the loader, and pins 7 and 8 (caught at 16-18 in
// before) stopped at 14 short of them
constexpr float STRAIGHT_IN_MAX_IN = 19;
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
constexpr float PIN9_BACK_IN = 47;
constexpr int PIN9_BACK_POWER = 110;       // out of 127
constexpr int PIN9_BACK_SLOW_POWER = 45;   // for the last PIN9_BACK_SLOW_IN, to stop on 47
constexpr float PIN9_BACK_SLOW_IN = 6;
constexpr int PIN9_BACK_TIMEOUT_MS = 2500;
constexpr float PIN9_END_THETA = 0;           // then turn to face this
constexpr int PIN9_TURN_TIMEOUT_MS = 1300;
// easeIn (goal 2's grabs, 2026-12-03): instead of full power until STRAIGHT_IN_SLOW_MM, the power eases down from
// STRAIGHT_IN_POWER at STRAIGHT_IN_EASE_FROM_MM to STRAIGHT_IN_SLOW_POWER at STRAIGHT_IN_SLOW_MM as the pin gets closer
std::uint32_t straightInGrab(const char* what, float heading, float maxIn, bool easeIn) {
    while (macros::isRunning(macros::Macro::PlaceRelease)) pros::delay(10);
    liftToLoad(); // it rode on the bottom up to here (LIFT_DOWN_WHILE_DRIVING, 2026-12-02)
    subsystems::setClaw(true);
    xMotors.move_velocity(subsystems::rpm(100));
    const std::uint32_t start = pros::millis();
    const lemlib::Pose from = chassis.getPose();
    bool caught = false;
    std::int32_t mm = 0;
    while (!stopAsked() && pros::millis() - start < STRAIGHT_IN_MAX_MS &&
           chassis.getPose().distance(from) < maxIn) {
        mm = clawSensor.get_distance();
        if (pros::millis() - start >= PIN3_CATCH_AFTER_MS && mm > 0 && mm <= subsystems::CLAW_CATCH_MM) {
            caught = true;
            break;
        }
        const float off = lemlib::angleError(heading, chassis.getPose().theta, false); // + = turn clockwise
        const int turn = static_cast<int>(std::clamp(off * STRAIGHT_IN_KP, -30.0f, 30.0f));
        // fast until the pin shows up on the claw sensor (STRAIGHT_IN_SLOW_MM), then gentle for the catch: at speed
        // the robot carried on into the cup after the claw closed and knocked pins out of their cups (2026-11-30)
        int power = (mm > 0 && mm <= STRAIGHT_IN_SLOW_MM) ? STRAIGHT_IN_SLOW_POWER : STRAIGHT_IN_POWER;
        if (easeIn && mm > STRAIGHT_IN_SLOW_MM && mm < STRAIGHT_IN_EASE_FROM_MM)
            power = STRAIGHT_IN_SLOW_POWER + (STRAIGHT_IN_POWER - STRAIGHT_IN_SLOW_POWER) * (mm - STRAIGHT_IN_SLOW_MM) /
                                                 (STRAIGHT_IN_EASE_FROM_MM - STRAIGHT_IN_SLOW_MM);
        leftMotors.move(power + turn);
        rightMotors.move(power - turn);
        pros::delay(10);
    }
    subsystems::setClaw(false);
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    std::printf("[auton t=%.1fs] %s: straight in %.1f in held on %.1f (started at %.1f, ended at %.1f), %s, sensor "
                "%d mm\n", runS(), what, chassis.getPose().distance(from), heading,
                std::remainder(from.theta, 360.0f), std::remainder(chassis.getPose().theta, 360.0f), caught ? "caught the pin" : "timed out, closed anyway",
                static_cast<int>(mm));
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
                  float backOutIn = GOAL5_STRAIGHT_BACK_SHORT_IN, float grabMaxIn = STRAIGHT_IN_MAX_IN) {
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
        goal5SideMove(spot.x, spot.y, NAN, false, GOAL5_SIDE_BACK_TIMEOUT_MS, [&] {
            if (!reset && chassis.getPose().distance(from) >= RESET_AFTER_BACK_IN) {
                resetWithLiftDown();
                reset = true;
            }
        }, true); // chained (2026-12-02); the turn after it, to 90, settles and is made exact
        if (!reset && !stopAsked()) resetWithLiftDown();
        // turned all the way, LemLib settling (2026-12-02: it ended FAST_TURN_EXIT_DEG early, and the drive to the
        // loader after it, to a point, arrived at the grab 5 deg twisted)
        if (!stopAsked()) {
            // (2026-12-02) not chained, but done once within GOAL5_SIDE_TURN_DONE_DEG and nearly stopped
            // (GOAL5_SIDE_TURN_STILL_DEG per 10 ms), instead of LemLib's own settle (within 1 deg for 200 ms, or 3 for
            // 500 ms). (Before, the same day: LemLib's settle and then an exact turn to within EXACT_TURN_DEG; the
            // turns were already within 0.5 deg)
            chassis.turnToHeading(PIN3_THETA, GOAL5_SIDE_TURN_TIMEOUT_MS,
                                  {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE});
            float last = chassis.getPose().theta;
            while (chassis.isInMotion() && !stopAsked()) {
                pros::delay(10);
                const float now = chassis.getPose().theta;
                if (std::fabs(lemlib::angleError(PIN3_THETA, now, false)) <= GOAL5_SIDE_TURN_DONE_DEG &&
                    std::fabs(now - last) < GOAL5_SIDE_TURN_STILL_DEG)
                    break;
                last = now;
            }
            chassis.cancelMotion();
            chassis.waitUntilDone();
            std::printf("[auton t=%.1fs] back to the loader: turned to %.2f\n", runS(), chassis.getPose().theta);
        }
        // then straight on toward the loader held on 90 by the inertial sensor, as the straight grab drives, until
        // PIN6_STRAIGHT_LAST_IN before where the last grab ended, and on into the grab without stopping (2026-12-02:
        // a drive to that point ending facing 90, stopped there, was tried the same day: it waited there)
        const lemlib::Pose end = goal5SideGrabEnd;
        liftToLoad(); // B's reset is over and the lift on its way up first, so the grab below doesn't wait mid-drive
        if (GOAL5_SIDE_RETURN_POSE && !stopAsked()) {
            // (2026-12-02) LemLib's move to a pose: onto pin 5's line (goal5SideLineY) and facing 90 together, aimed at
            // where the last grab ended and handed over to the grab, still rolling, PIN6_STRAIGHT_LAST_IN short of it.
            // Held on 90 alone kept the heading but the grabs walked 2 in right a cycle (y 55.4, 53.2, 51.3; pin 8
            // missed); steered onto the line by heading alone, they started 4-6 deg twisted. The same move waited for
            // to settle at the hand-over point started the grabs at y 56.1 heading 89.9, but stopped there
            chassis.moveToPose(end.x, goal5SideLineY, PIN3_THETA, TO_PIN6_TIMEOUT_MS,
                               {.forwards = true, .lead = PIN6_LEAD});
            while (chassis.isInMotion() && chassis.getPose().x < end.x - PIN6_STRAIGHT_LAST_IN && !stopAsked())
                pros::delay(10);
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // rolls on into the grab instead of braking
            chassis.cancelMotion();
            chassis.waitUntilDone();
            chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
        }
        const std::uint32_t heldStart = pros::millis();
        while (!GOAL5_SIDE_RETURN_POSE && !stopAsked() && chassis.getPose().x < end.x - PIN6_STRAIGHT_LAST_IN &&
               pros::millis() - heldStart < GOAL5_SIDE_HELD_TIMEOUT_MS) {
            // steered onto the grabs' line (goal5SideLineY): facing 90 the robot's left is +y, so short of the line
            // (y below it) it heads a little left of 90 (less than 90), at a point GOAL5_SIDE_LINE_LOOKAHEAD_IN ahead
            // GOAL5_SIDE_STEER_TO_LINE false (2026-12-02): held on 90 all the way. Steering onto the line leaned the robot
            // up to 15 deg and the grabs started 4-6 deg twisted (84.5-86.3) though the turn had left it within 1.2
            const bool square = !GOAL5_SIDE_STEER_TO_LINE ||
                                chassis.getPose().x >= end.x - PIN6_STRAIGHT_LAST_IN - GOAL5_SIDE_SQUARE_LAST_IN;
            const float lineOff = square ? 0 : goal5SideLineY - chassis.getPose().y;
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
    const std::uint32_t closedAt = straightInGrab(grabOnly ? "pin 9" : "pin 6-8", PIN3_THETA, grabMaxIn, GOAL5_SIDE_FACE);
    // (anchorOnPin("pin 6-8") was here, 2026-11-29: taken out, goal 2's scores were more consistent without it)
    if (grabOnly) return;

    // and score it the way pin 5 was: back off still intaking, face the fifth goal, straight there lifting to the
    // first pin's score height (GOAL2_LIFT_DEG), score
    // as pin 5, and lifting the same way, once it has backed LIFT_AFTER_BACK_IN out of the loader (2026-11-30: it
    // lifted only at the drive in to the goal, its last part since the drive near the goal was added, too late)
    // the intake keeps running CLAW_INTAKE_AFTER_MS (2 s) after the grab, as pins 1-4's (2026-11-30: it stopped as the
    // lift started, 8 in into the back-up)
    backOntoGoal5Line(false, scoreDeg, backOutIn, false);
    liftDrive(scoreDeg, goal5Target().x, goal5Target().y, goal5Target().theta, TO_GOAL5_TIMEOUT_MS, closedAt, 127, LIFT_PERCENT,
              GOAL5_EXIT_WITHIN_IN, floorDeg, GOAL5_SCORE_EARLY_IN, 0, GOAL5_PUSH_ON_IN,
              GOAL5_LEAD, slowWithinIn, slowSpeed, GOAL5_ALWAYS_PUSH && goal5PushOn); // the score starts on the stall; no stall: on in, at most
                                                     // GOAL5_PUSH_ON_IN
    finishScore();
    if (liftAfterDeg >= 0) {
        while (macros::isBusy()) pros::delay(10); // the scoring motion, outtake included, is over
        cascade.move_absolute(liftAfterDeg, subsystems::rpm(LIFT_PERCENT));
    }
}

// TEST (2026-11-30): true = james_67 starts at pin 4's goal point and runs from pin 5's back-up on (place the robot
// there, as if it had just scored pin 4). false = the whole routine
constexpr bool TEST_FROM_PIN4_GOAL = false;
// 2026-11-30: true = james_67 stops right after pin 5's grab (and its wait); its score and pins 6-8 don't run
constexpr bool STOP_AFTER_PIN5_GRAB = false; // (true: the "pin 5 try" path below instead, 2026-11-30)
// and instead, after pin 5's grab, tries this way toward goal 2, then stops (2026-11-30)
constexpr float PIN5_TRY_BACK_IN = 20;
constexpr int PIN5_TRY_BACK_TIMEOUT_MS = 1500;
constexpr float PIN5_TRY_THETA = 225;
constexpr float PIN5_TRY_X = -30;
constexpr float PIN5_TRY_Y = 45;
constexpr int PIN5_TRY_TIMEOUT_MS = 2500;
// set by pin5Test() (Tests tab, "PIN5 TEST"): james_67 starts at pin 4's goal as above and runs pins 5-8 (it ended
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

// Qual routine 2
void james_67() {
    runStartMs = pros::millis();
    fastBackups = true; // (driveBack: its long back-ups keep their speed to the end, 2026-11-30)
    // The inertial sensor's heading creep, measured while the robot last stood still (imuwatch.cpp). A good sensor
    // reads under 0.02 deg/s. Every 0.1 deg/s is 4 deg of heading by 40 s into the run, about 3 in off over a 40 in
    // drive: the first thing to rule out when the pose drifts late in a run (2026-12-01)
    std::printf("[auton] heading creep standing still before this run: %+.3f deg/s (good: under 0.02)\n",
                imuwatch::driftDps());
    pinAnchorX = pinAnchorY = pinAnchorTheta = NAN; // set again by this run's first pin-3 catch (anchorOnPin)
    goal5SideLineY = NAN; // set again by pin 5's grab
    chassis.setPose(0, 0, 0);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD); // driver control sets it back to COAST when it starts

    // TEST (2026-11-30): start where pin 4's score should end, at its goal point facing 180, and run from pin 5's
    // back-up on. Everything before it is skipped. TEST_FROM_PIN4_GOAL = false for the whole routine
    const bool fromPin4 = TEST_FROM_PIN4_GOAL || pin5OnlyTest;
    if (pin5OnlyTest) {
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

    // toggleB one full turn. The colour toggle is paused meanwhile so it doesn't fight it. (Spinning until the
    // optical sensor saw our alliance colour, subsystems::spinToAllianceColour(), was tried and swapped for this;
    // turning it during the first drive instead of before was tried and taken out)
    subsystems::pauseColourToggle(true);
    subsystems::spinTo(toggleB, toggleB.get_position() + START_TOGGLE_DEG, subsystems::rpm(100));
    subsystems::pauseColourToggle(false);

    // first goal. moveToPose doesn't wait, so the robot is already moving during the lift delay
    chassis.moveToPose(GOAL_X, GOAL_Y, GOAL_THETA, TO_GOAL_TIMEOUT_MS, {.forwards = true});
    pros::delay(LIFT_DELAY_MS);
    cascade.move_absolute(TO_GOAL_LIFT_DEG, subsystems::rpm(LIFT_PERCENT));
    // exactly R1's motion, no outtake after letting go (2026-11-30; the old way, classic, with the 0.3 s outtake waited
    // for, was used from 2026-11-29)
    scoreNoOuttake = true;
    waitPoseThenScore(GOAL_X, GOAL_Y, GOAL_THETA);
    scoreNoOuttake = false;
    finishScore(true); // waits the 0.3 s after letting go (no outtake in it) before backing away (2026-11-30)
    // B's reset on the way back, once clear of the goal (RESET_AFTER_BACK_IN), before the first pin's grab. It
    // carries on during the grab (it doesn't use the claw); the lift to the second goal waits for it (liftDrive)
    driveBack(BACK_IN, BACK_TIMEOUT_MS, [] { macros::request(macros::Macro::ResetAll, true); }, RESET_AFTER_BACK_IN);

    // first pin
    const std::uint32_t closedAt = grabPin(PIN_X, PIN_Y, PIN_THETA, POSE_EXIT_WITHIN_IN, PIN12_CATCH_AFTER_MS, true,
                                           TO_PIN_TIMEOUT_MS, PIN12_CATCH_WITHIN_IN);

    // turn on the spot to face the goal first, so the drive there is a straight line: from facing -45 the one
    // curved drive to facing 90 ran out of time about 9 in short, twice (2026-11-28/29), as at the third goal
    turnToPointFast(GOAL2_X, GOAL2_Y, RETURN_TURN_TIMEOUT_MS); // ends within 3 deg, not settled (2026-11-30)
    // second goal: GOAL2_LIFT_DEG (500 deg; was level 1 alliance height, 440)
    scoreSoft = true; // the pin often bounced out of the cup here (2026-11-30; R1's motion with no outtake was tried
    // the same day by mistake, meant for the preload)
    liftDrive(GOAL2_LIFT_DEG, GOAL2_X, GOAL2_Y, GOAL2_THETA, TO_GOAL2_TIMEOUT_MS, closedAt);
    scoreSoft = false;
    finishScore();
    // B's reset on the way back, once clear of the goal, as after the first goal: the lift stayed up at the goal's
    // height through the second pin's grab (2026-11-29). The lift to the third goal waits for it (liftDrive)
    while (macros::isBusy()) pros::delay(10); // the score's outtake is over first: B would cancel it
    driveBack(BACK_IN, BACK_TIMEOUT_MS, [] { macros::request(macros::Macro::ResetAll, true); }, RESET_AFTER_BACK_IN);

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
    thirdPinCycle(subsystems::CASCADE_ALLIANCE[3] + PIN4_LIFT_EXTRA_DEG, STACK_PLACE_FLOOR_HIGH_DEG, PIN4_X, PIN4_Y,
                  GOAL4_X, GOAL4_Y,
                  LEVEL4_MAX_SPEED, true, PIN4_SCORE_EARLY_IN, PIN4_STALL_WAIT_MS, PIN4_PUSH_ON_IN,
                  PIN4_SLOW_WITHIN_IN, PIN4_SLOW_SPEED);
    } // (end of the part TEST_FROM_PIN4_GOAL skips)

    // after the fourth pin's score: wait for the scoring motion to end completely (its outtake too) before backing
    // away: leaving straight away sometimes knocked the stack over (2026-11-27; a further 0.3 s wait was tried)
    // PIN5 TEST (2026-12-02): the robot starts against the loader holding pin 5, so its grab is skipped too
    std::uint32_t closed5At = pros::millis();
    if (!pin5OnlyTest) { // (pin 5's grab; not indented, to keep the diff small)
    while (macros::isBusy()) pros::delay(10);

    // back up + B and turn to 90 again, then the fifth pin the same way as pins 3 and 4: dead straight ahead along 90
    // (straightAheadTo), aimed PIN_SEARCH_PAST_IN past the point (2026-11-30). (Turned with the team's turn to face
    // the pin's point itself before that, 2026-11-29: that small turn ended still spinning and was the least exact;
    // straight along 90 had caught it 1.8 in to the left back when pin 5's point was 1 in right of pin 4's)
    backUpAndTurn(PIN5_BACK3_IN);
    exactTurn("pin 5", PIN3_THETA); // then onto 90 exactly (2026-11-30)
    // L2's grab (claw closed, intaking all the way: grabPinL2) for this pin (2026-11-29; L1's was used before)
    // dead straight along 90 from where the back-up left it, as pins 3 and 4. (Steering onto the pin's line, y PIN5_Y,
    // ending facing 90, was tried 2026-11-30 and taken out; the back-up is shorter instead, PIN5_BACK3_IN)
    // L2's grab (claw closed, intaking), driving in until the claw touches the loader and backing off from it
    // (PIN5_CREEP_*), then a PIN5_GOT_WAIT_MS wait, still intaking, before backing up (2026-11-30; L1's grab was tried
    // the same day and taken out)
    const lemlib::Pose from5 = chassis.getPose();
    while (macros::isRunning(macros::Macro::PlaceRelease)) pros::delay(10); // its outtake would stop the intake
    liftToLoad(); // it rode on the bottom up to here (LIFT_DOWN_WHILE_DRIVING, 2026-12-02)
    subsystems::setClaw(false);
    xMotors.move_velocity(subsystems::rpm(100));
    lastCatch.valid = false;
    // full speed to PIN5_CREEP_FROM_X, ending still moving at the creep power (no slowing down, no stop)
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // the ~10 ms between this drive's end and the creep: coast
    chassis.moveToPoint(PIN5_CREEP_FROM_X, from5.y, TO_PIN_TIMEOUT_MS,
                        {.forwards = true, .maxSpeed = PIN5_IN_MAX_SPEED,
                         .minSpeed = static_cast<float>(PIN5_CREEP_POWER), .earlyExitRange = 1});
    chassis.waitUntilDone();
    // then straight on at the creep power until it touches the loader
    const lemlib::Pose creepFrom = chassis.getPose();
    leftMotors.move(PIN5_CREEP_POWER);
    rightMotors.move(PIN5_CREEP_POWER);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    const std::uint32_t creepStart = pros::millis();
    int slowMs = 0;
    bool touched = false;
    while (!stopAsked() && pros::millis() - creepStart < PIN5_CREEP_MAX_MS &&
           chassis.getPose().distance(creepFrom) < PIN5_CREEP_MAX_IN) {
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
    const float touchX = chassis.getPose().x;
    // back off from the loader to the spot to intake from
    if (touched && !stopAsked()) driveBack(PIN5_BACK_OFF_IN, PIN5_BACK_OFF_TIMEOUT_MS, nullptr, 0, 0.2);
    closed5At = pros::millis();
    std::printf("[auton t=%.1fs] pin 5: from x %.1f, creeping from x %.1f, %s at x %.1f, backed off to x %.1f, sensor "
                "%d mm\n", runS(), from5.x, creepFrom.x, touched ? "touched the loader" : "never touched (gave up)",
                touchX, chassis.getPose().x, static_cast<int>(clawSensor.get_distance()));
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

    // back off still intaking, then to the fifth goal lifting to 300 on the way, and score there. The claw stays
    // closed from the grab until the scoring motion opens it
    // back off onto the goal's line and turn to face it (backOntoGoal5Line), so the drive there is a straight line;
    // the intake runs on the normal CLAW_INTAKE_AFTER_MS after the grab (liftDrive stops it)
    backOntoGoal5Line(false, GOAL5_LIFT_DEG, GOAL5_STRAIGHT_BACK_SHORT_IN); // lifting on the back-up (2026-11-30)
    // (no outtake after letting go, only the 0.3 s wait, was tried 2026-11-30 and taken out: it outtakes again)
    // exactly R1's motion but no outtake after letting go (scoreNoOuttake, 2026-11-30), lifted to 400, starting only
    // once the robot is all the way at the goal's point
    // (or stalls against it): starting SCORE_EARLY_IN (4 in) out, the claw opening cut the drive off about 3.7 in short.
    // (The preload's old way, classic, with the 0.3 s outtake waited for, was used from 2026-11-29 to 2026-11-30)
    scoreNoOuttake = true;
    liftDrive(GOAL5_LIFT_DEG, goal5Target().x, goal5Target().y, goal5Target().theta, TO_GOAL5_TIMEOUT_MS, closed5At, 127, LIFT_PERCENT,
              GOAL5_EXIT_WITHIN_IN, macros::NO_PLACE_FLOOR, PIN5_SCORE_EARLY_IN, 0, GOAL5_PUSH_ON_IN,
              GOAL5_LEAD, 0, 127, GOAL5_ALWAYS_PUSH);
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
    // the seventh, level 2 (700), letting go at STACK_PLACE_FLOOR_DEG at the lowest; the eighth, level 3 (900), at
    // STACK_PLACE_FLOOR_HIGH_DEG at the lowest
    if (lowLift) wallPinCycle(GOAL2_LIFT_DEG);
    else wallPinCycle(AUTON_LEVEL2_DEG, -1, STACK_PLACE_FLOOR_DEG);
    goal5PushOn = true;
    // (pin 8 slower for the last PIN4_SLOW_WITHIN_IN, as pin 4, 2026-11-30, taken out 2026-12-01: the drive in now as
    // pins 5-7's. The slow zone's wait doesn't watch for a stall, and with the pose drifted pin 8 reached the goal
    // while the odometry still read 16.7 in out: it pushed against the goal for the drive's whole 2.5 s, two runs)
    if (lowLift) wallPinCycle(GOAL2_LIFT_DEG, -1, macros::NO_PLACE_FLOOR, false, 0, 0, 127, GOAL5_STRAIGHT_BACK_IN);
    else wallPinCycle(AUTON_LEVEL3_DEG, -1, STACK_PLACE_FLOOR_HIGH_DEG, false, 0, 0, 127,
                 GOAL5_STRAIGHT_BACK_IN); // pin 8, deepest in the loader: backs out the full 15 in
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

    // rest of the routine goes here
}

// Tests tab, "PIN5 TEST": from pin 5's back-up out of the loader on (pin 5's score, pins 6-8, pin 9). Place the robot
// against the loader facing it, as at the end of pin 5's grab, pin 5 in the claw (2026-12-02; it started where pin
// 4's score ends before). Refuses under field control
void pin5Test() {
    if (pros::competition::is_connected()) {
        std::printf("[auton] PIN5 TEST refused: field control is connected\n");
        return;
    }
    pin5OnlyTest = true;
    james_67();
    pin5OnlyTest = false;
}

// Qual routine 3, "67james" on the selector (the default)
void james67b() {
    fastBackups = false;
    // twice: the odometry task can write over a setPose that lands in the middle of its update (umbmark.cpp)
    chassis.setPose(0, 0, 0);
    pros::delay(20);
    chassis.setPose(0, 0, 0);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD); // driver control sets it back to COAST when it starts

    // the wiggle: forward, back, forward again (the last one longer). (toggleA's 720 deg spin after it was tried
    // and taken out)
    const int powers[] = {WIGGLE_POWER, -WIGGLE_POWER, WIGGLE_POWER};
    const int times[] = {WIGGLE_MS, WIGGLE_MS, WIGGLE_LAST_MS};
    for (int i = 0; i < 3; ++i) {
        if (stopAsked()) return;
        leftMotors.move(powers[i]);
        rightMotors.move(powers[i]);
        pros::delay(times[i]);
    }
    leftMotors.brake(); // HOLD
    rightMotors.brake();
    if (teachPause("the wiggle")) return;

    // back off, then to the first goal lifting to 300 on the way, and score there
    driveBack(J67_BACK_IN, J67_BACK_TIMEOUT_MS);
    if (teachPause("the first back-off")) return;
    liftDrive(J67_GOAL1_LIFT_DEG, J67_GOAL1_X, J67_GOAL1_Y, J67_GOAL1_THETA, TO_J67_GOAL1_TIMEOUT_MS, pros::millis());
    finishScore(true); // the full 0.3 s outtake before backing off, as james_67's first goal
    if (teachPause("the drive to the goal and the score")) return;
    // THE WALL PIN, the way it was shown by hand on 2026-11-27 (Y-button marks, robot pushed from the start
    // position). The pin sits in a narrow gap ("the tunnel") with another piece just left of it. The robot comes
    // in from the side, facing along the wall, and turns left into the gap: the turn swings the robot's front-left
    // edge across and knocks the other piece away, and leaves the robot pointing up the tunnel. The marks:
    //   4  (9.25, -2.54) facing 86.9   alongside, about to turn        = J67_SIDE_*
    //   5  (9.73, -0.94) facing 36.6   turned: the edge has swept the other piece away
    //   6  (11.31, -0.90) facing 31.7  facing the pin                  = J67_MOUTH_*
    //   7  (11.80, -0.24) facing 31.3  pushed in with the intake spinning: the pin intakes  = J67_PIN1_*
    // Between 5 and 6 the robot was slid 1.4 in sideways by hand, which it cannot drive. So from mark 4 it turns
    // to face mark 6, drives the 2.6 in to it, turns to the tunnel's heading and drives in: the same poses at 4, 6
    // and 7, with the sweep made by the two turns. Mark 5 is not used.
    // Getting to mark 4 from the goal was not shown (the start of the recording stood in for it), so this is a
    // guess: straight back off the goal to x = J67_BACKOFF_X, across to a point J67_SIDE_RUNUP_IN short of mark 4,
    // turn to face along the wall, and run up to mark 4 on a straight line.
    // Tried before, all missed: back 9 in, turn to 45, 16 in forward with no steering (veered 4 to 10 deg left,
    // once swung 72 deg round its right side on the wall), a timed right-side nudge, a swing to 35 / 10, and a
    // straight drive up the line through (13.51, -0.13) at 30.9 (reached the point but 12 deg left of the
    // heading, and took the piece on the left)
    {
        const lemlib::Pose at = chassis.getPose();
        const std::uint32_t start = pros::millis();
        chassis.moveToPoint(J67_BACKOFF_X, at.y, J67_LINEUP_TIMEOUT_MS, {.forwards = false});
        waitMoveWithin(J67_BACKOFF_X, at.y, J67_LINEUP_EXIT_IN); // early exit (was LemLib's own 0.5 in)
        if (stopAsked()) return;
        const lemlib::Pose end = chassis.getPose();
        std::printf("[auton t=%.1fs] back off the goal to x %.1f: ended (%.2f, %.2f) heading %.1f after %u ms\n", runS(),
                    J67_BACKOFF_X, end.x, end.y, end.theta, static_cast<unsigned>(pros::millis() - start));
    }
    const float sideRad = lemlib::degToRad(J67_SIDE_THETA);
    const float runupX = J67_SIDE_X - J67_SIDE_RUNUP_IN * std::sin(sideRad);
    const float runupY = J67_SIDE_Y - J67_SIDE_RUNUP_IN * std::cos(sideRad);
    {
        const lemlib::Pose at = chassis.getPose();
        settleTurn("to the run-up", lemlib::radToDeg(std::atan2(runupX - at.x, runupY - at.y)), J67_TURN1_TIMEOUT_MS);
        if (stopAsked()) return;
        const std::uint32_t start = pros::millis();
        chassis.moveToPoint(runupX, runupY, J67_RUNUP_TIMEOUT_MS, {.forwards = true, .maxSpeed = J67_RUNUP_MAX_SPEED});
        waitMoveWithin(runupX, runupY, J67_LINEUP_EXIT_IN); // early exit (was LemLib's own 0.5 in)
        if (stopAsked()) return;
        const lemlib::Pose end = chassis.getPose();
        std::printf("[auton t=%.1fs] run-up point (%.2f, %.2f): ended (%.2f, %.2f) heading %.1f, %.2f in off, after %u ms\n", runS(),
                    runupX, runupY, end.x, end.y, end.theta, end.distance(lemlib::Pose(runupX, runupY)),
                    static_cast<unsigned>(pros::millis() - start));
    }
    settleTurn("along the wall", J67_SIDE_THETA, J67_TURN1_TIMEOUT_MS);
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
    // 0.8 in short of mark 1 (J67_IN_*), turn on the spot to mark 2's heading, then one slow push forward of
    // J67_PUSH_IN that eases the heading round from mark 2's to mark 4's. That ends on mark 4 exactly and passes
    // within about 0.3 in of mark 3. Mark 2's position is the one thing it does not reproduce: the robot turns
    // 2.2 in short of it and 1.8 in to its right, and makes that up during the push.
    // What this replaces (untaught guesses of 2026-11-27): a drive to an "alongside" point, a turn toward a
    // "mouth" point, a slow drive to it, a turn "up the tunnel" and a slow drive in, which S-curved and knocked
    // all three pieces over.
    {
        const std::uint32_t start = pros::millis();
        chassis.moveToPoint(J67_IN_X, J67_IN_Y, J67_RUNUP_TIMEOUT_MS, {.forwards = true, .maxSpeed = J67_RUNUP_MAX_SPEED});
        waitMoveWithin(J67_IN_X, J67_IN_Y, J67_DRIVE_IN_EXIT_IN); // early exit (was LemLib's own 0.5 in)
        if (stopAsked()) return;
        const lemlib::Pose end = chassis.getPose();
        std::printf("[auton t=%.1fs] drives in (%.2f, %.2f): ended (%.2f, %.2f) heading %.1f, %.2f in off, after %u ms\n", runS(),
                    J67_IN_X, J67_IN_Y, end.x, end.y, end.theta, end.distance(lemlib::Pose(J67_IN_X, J67_IN_Y)),
                    static_cast<unsigned>(pros::millis() - start));
    }
    // The claw CLOSES here, after the drive in, and stays closed through the turn and into the tunnel (asked for
    // on 2026-11-27 after the first run of this section, which went in with it open, L1's way). The scoring
    // motion left it open; that motion must be over first, or the two would fight over the claw
    while (macros::isRunning(macros::Macro::PlaceRelease) && !stopAsked()) pros::delay(10);
    if (stopAsked()) return;
    subsystems::setClaw(false);
    // The turn that gets the pin out goes J67_OUT_EXTRA_DEG further left than mark 2's heading, then comes back to
    // it before the push ("turn more, like 15 degrees more, before turning back and going forward to get the
    // pin", 2026-11-27). In a teaching run the stop comes after the first of the two
    // nearly a turn on the spot, creeping forward a fraction of an inch while it turns left (J67_SWEEP_*,
    // 2026-11-27; a plain turn on the spot and a wide forward curve were tried).
    // Ends when the heading reaches the target or J67_OUT_TURN_TIMEOUT_MS is up
    {
        const float target = J67_OUT_THETA - J67_OUT_EXTRA_DEG;
        const float startHeading = chassis.getPose().theta;
        const lemlib::Pose startPose = chassis.getPose();
        const std::uint32_t start = pros::millis();
        rightMotors.move(J67_SWEEP_RIGHT_POWER);
        leftMotors.move(J67_SWEEP_LEFT_POWER);
        while (pros::millis() - start < J67_OUT_TURN_TIMEOUT_MS && !stopAsked() &&
               lemlib::angleError(target, chassis.getPose().theta, false) < 0)
            pros::delay(10);
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        std::printf("[auton t=%.1fs] gets the pin out, curving: turn to %.1f, heading %.1f -> %.1f, moved %.2f in, after %u ms\n", runS(),
                    target, startHeading, chassis.getPose().theta, chassis.getPose().distance(startPose),
                    static_cast<unsigned>(pros::millis() - start));
    }
    if (stopAsked()) return;
    settleTurn("back to the tunnel", J67_OUT_THETA, J67_TURN1_TIMEOUT_MS);
    if (stopAsked()) return;
    // (the intake used to start here, before the last drive: against the pin it shoved the robot about 2 in
    // BACKWARD at the start of that drive, every time. It now starts J67_INTAKE_AFTER_MS into the drive, see below)
    // (2026-11-27, later: the points are now the fourth teaching run's, see J67_IN_* and J67_PIN1_*; the moves
    // are the same.)
    // INTO THE TUNNEL, INTAKING: taught on the third teaching run (2026-11-27). The routine stopped right here,
    // after the turn, at (10.08, -2.22) facing 34.2, and the robot was pushed in to where the pin intakes: one
    // mark, (13.46, 0.94) facing 29.3 = J67_PIN1_*. The hand went 3.3 in straight ahead and then slid about 1.6 in
    // to the right ("it's not necessarily a straight line"), which the robot cannot do. So: the drive in now goes
    // 0.5 in further, as asked (J67_IN_*), which takes up part of that; from the turn the robot drives slowly
    // along the straight line from where it is to the mark, steering onto it; and it finishes with a small turn
    // to the mark's heading (the earlier recording had the same small left turn at the end: "proofing").
    // What this replaces: one 4.3 in push easing the heading from 33.5 to 14.8 (second teaching run), which ran
    // out of time 3.5 in in, 16 deg past its heading: jammed.
    // (2026-11-27, 17:15: the push is now a plain straight push, J67_TUNNEL_PUSH_IN forward holding the heading
    // the turn left, measured from where the robot stands, with no steering at a point. The version above steered
    // along a line to an absolute point: its line was 13 deg off the robot's heading, so it swung to 55 deg and
    // back, and it relied on the pose right after a turn, which reads up to 0.75 in off.)
    // the push follows the straight line into mark 2 at J67_OUT_THETA, steering gently back onto it (the turn
    // was made 0.6 in left of it, see J67_IN_X), and ends J67_TUNNEL_PAST_IN past mark 2
    // (the push into the tunnel, lineDrive to just past mark 2, was the first of two goes in and taken out on
    // 2026-11-27: it ended with the sensor at 114 mm, no pin; the last move below is the go that gets it, 27 mm)

    // grab, then turn to J67_TURN3_THETA (40), still intaking, then stop the intake. (A right-side-only nudge before
    // the grab was tried and taken out.)
    // (Tried and taken out: the early catch during the drive, closing straight after the drive, turning to 35 after
    // the grab, L1's grab at the 0 / 25 deg turn, a timed right-side nudge and a right-side swing before the grab)
    // the grab: close, and intake from here
    subsystems::setClaw(false);
    const std::uint32_t closedAt = pros::millis();
    std::printf("[auton t=%.1fs] claw closed again, before the last move (sensor %d mm)\n", runS(),
                static_cast<int>(clawSensor.get_distance()));
    // (a right-side-only swing back to 40 here, which pulled the robot out between the two goes in, was taken out on
    // 2026-11-27)
    // AFTER THE PIN: one more movement, shown by hand after a full run (2026-11-27, one Y mark, the robot pushed
    // on from where the routine ended): (14.51, 3.36) facing 9.3 = J67_AFTER_*, "it turns and drives a little".
    // From where the routine ends (about (12.4, 0.7) facing 40) that mark is 3.4 in almost straight ahead, with
    // the robot turned 31 deg left once there. By hand the two happened together; the robot drives the 3.4 in
    // first, holding the heading that points at the mark, and then turns on the spot to 9.3. Turning first and
    // then driving 3.4 in would end 1.7 in to the left of the mark. The intake runs all the way through
    {
        const lemlib::Pose at = chassis.getPose();
        const lemlib::Pose after(J67_AFTER_X, J67_AFTER_Y);
        // straight on along the heading the turn back to the tunnel left it at: it is already aimed (a turn to face
        // the point first was taken out, 2026-11-27). The point only sets how far it drives
        const float ahead = at.theta;
        easeDrive("drives a little", at.distance(after), ahead, ahead, J67_LAST_DRIVE_MAX_MS, J67_GOT_PIN_MM,
                  J67_INTAKE_AFTER_MS);
        if (stopAsked()) return;
        settleTurn("turns", J67_AFTER_THETA, J67_TURN1_TIMEOUT_MS);
        if (stopAsked()) return;
    }
    // then back to J67_BACK45_THETA: the left side forward and the right side backward at J67_BACK45_POWER (a turn
    // clockwise on the spot), until the heading gets there or J67_TURN1_TIMEOUT_MS is up. The intake keeps going
    {
        const float startHeading = chassis.getPose().theta;
        const std::uint32_t start = pros::millis();
        leftMotors.move(J67_BACK45_POWER);
        rightMotors.move(-J67_BACK45_POWER);
        while (pros::millis() - start < J67_TURN1_TIMEOUT_MS && !stopAsked() &&
               lemlib::angleError(J67_BACK45_THETA, chassis.getPose().theta, false) > 0)
            pros::delay(10);
        leftMotors.brake(); // HOLD
        rightMotors.brake();
        std::printf("[auton t=%.1fs] back to %.0f, left forward / right back: heading %.1f -> %.1f after %u ms\n", runS(),
                    J67_BACK45_THETA, startHeading, chassis.getPose().theta,
                    static_cast<unsigned>(pros::millis() - start));
    }
    if (stopAsked()) return;
    if (pros::millis() - closedAt < subsystems::CLAW_INTAKE_AFTER_MS)
        pros::delay(subsystems::CLAW_INTAKE_AFTER_MS - (pros::millis() - closedAt));
    xMotors.brake();

    // then straight back J67_SCORE2_BACK_IN, turn to face the first goal's point, and score the pin there at alliance
    // level 1, lifting on the way (the same goal as the first score, ending facing J67_GOAL1_THETA)
    {
        const std::uint32_t backStart = pros::millis();
        driveBack(J67_SCORE2_BACK_IN, J67_SCORE2_BACK_TIMEOUT_MS, nullptr, 0, J67_SCORE2_BACK_EXIT_IN);
        std::printf("[auton t=%.1fs] back %.0f in before the last goal: %u ms\n", runS(), J67_SCORE2_BACK_IN,
                    static_cast<unsigned>(pros::millis() - backStart));
    }
    if (stopAsked()) return;
    // the lift starts up now, during the turn, instead of at the start of the drive to the goal
    cascade.move_absolute(AUTON_LEVEL1_DEG, subsystems::rpm(LIFT_PERCENT));
    {
        const lemlib::Pose at = chassis.getPose();
        settleTurn("to the goal", lemlib::radToDeg(std::atan2(J67_SCORE2_X - at.x, J67_SCORE2_Y - at.y)),
                   J67_TURN1_TIMEOUT_MS);
    }
    if (stopAsked()) return;
    liftDrive(AUTON_LEVEL1_DEG, J67_SCORE2_X, J67_SCORE2_Y, J67_GOAL1_THETA, TO_J67_GOAL1_TIMEOUT_MS,
              closedAt);
    finishScore();

    // rest of the routine goes here
}
