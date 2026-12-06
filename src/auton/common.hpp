// The autonomous toolbox: what both routines use (skills.cpp, farSide.cpp). Definitions in common.cpp.
// - the test-run stop button (Y) and the teaching run, the run clock (runS, the [auton t=..s] stamps)
// - the watchers every wait loop runs through stopAsked(): the claw's rollers after a grab (skills), the intake
//   once the pin is in (farside)
// - waits (waitPose), the scoring motion (startScore, finishScore, waitPoseThenScore and its settings), back-ups
//   (driveBack), L1's grab (grabPin), lift-and-drive-to-a-goal (liftDrive)
// Inches and degrees; each routine starts at 0, 0 facing 0 deg (= +y), clockwise positive.
// The numbers here are shared: changing one changes both routines. Each routine's own numbers are in
// skillsNumbers.hpp and farSideNumbers.hpp
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include "main.h"
#include "macros.hpp"
#include "robot-config.hpp"
#include "subsystems.hpp"

namespace auton {

// STOP BUTTON FOR TEST RUNS (2026-11-27). While a routine is run as a test (hold A, press B or X; controls.cpp
// calls setTestRun), pressing Y stops it at once, wherever it is: the move in progress is cancelled, the drive
// holds, and the routine returns at its next check. Driver control then lets the drive coast, so the robot can be
// pushed by hand from there, and records the path. Never in a match: autonomous() does not set this.
// (Before this, three versions of a "teaching run" stopped at a place picked in the code, each time the wrong one,
// and a fourth paused after every movement.)
extern bool testRun;     // this run was started as a test
extern bool testStopped; // Y was pressed during it
extern bool testYBefore;  // Y's last state: a Y still held from before must be let go first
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
extern int teachStopAfterTurn;
extern bool teachRun;
extern int teachTurns;

// when skills started: the [auton t=..s] stamps
// (2026-12-06, "like driver where once it grabs it jst stops intaking") the autons' rollers stop the moment a grab
// closes the claw, as L1 in driver control (L1_STOP_INTAKE_ON_CATCH). They kept intaking CLAW_INTAKE_AFTER_MS (2 s)
// after the grab before. Every "2 s after the grab" timer in this file reads this number; L2-style grabs (pin 5's
// straight-in, L2_GOT_PIN) still intake while they push in, then stop at the first check.
// subsystems::CLAW_INTAKE_AFTER_MS puts the 2 s back
constexpr std::uint32_t AUTON_INTAKE_AFTER_GRAB_MS = 0;
// a grab's claw close: the claw shuts and, with AUTON_INTAKE_AFTER_GRAB_MS 0, the rollers stop with it
void grabClose();
extern std::uint32_t runStartMs;
float runS();
// (2026-12-06, "it keeps spinning the rollers even after picking the pin up high, which leads it to push the pin out
// of the cup") the claw's rollers after a grab, in skills. They are meant to intake CLAW_INTAKE_AFTER_MS (2 s)
// after the claw closes and then stop, but that stop is only made inside three wait loops (liftDrive's two and
// straightInScore's): with no such loop running at the 2 s mark they ran on until the score began (startScore
// stops them), with the pin already lifted. This check runs from stopAsked(), which every wait loop calls. With the
// claw closed and the rollers still told to intake it stops them CLAW_INTAKE_AFTER_MS after it first saw that, or
// as soon as the lift is above ROLLERS_STOP_ABOVE_DEG (the pin is up high: the scores at 824 and above), whichever
// comes first, and prints what BOTH rollers were doing (the [place] line reads one of the two motors only).
// Every grab in skills is L1's (claw open while the rollers pull in), so a closed claw means the pin is caught.
// rollersWatchOn is false in every other routine: nothing changes there
constexpr double ROLLERS_STOP_ABOVE_DEG = 700; // lift degrees; 0 = by the time alone
extern bool rollersWatchOn;
extern std::uint32_t rollersHeldSince; // millis() when the claw was first seen closed with the rollers intaking; 0 = not
void rollersWatch();
// true once Y has been pressed in a test run. Call it in every wait loop and after every step
bool stopAsked();
// wait for the LemLib move that is running, or for Y
void waitMove();
// farSide wiggles first: forward, back, forward again at WIGGLE_POWER, WIGGLE_MS each, the last forward
// WIGGLE_LAST_MS so it comes back in (each part first has to stop the last one). Straight motor power, not a
// LemLib drive: a 5 in moveToPoint only got about 1.2 in in 0.8 s and the drive back then counted as already there
// (2026-11-26). Driving each part by distance (5 in, back 3, forward to 5) was tried and taken out
constexpr int WIGGLE_POWER = 100; // of 127
constexpr int WIGGLE_MS = 200;
constexpr int WIGGLE_LAST_MS = 400; // was 200, then 300
// (2026-12-04) the lift's zero is the real bottom stop now (the re-zero at program start, startupReset in
// controls.cpp): it was where the lift sat at power-on, which the first homing found ~275-295 above the bottom
// (read -294 / -273). The first lift of each routine, set against the old zero, goes up that much more
constexpr double STARTUP_ZERO_OFFSET_DEG = 280;
// the last move's drive moves on as soon as the claw sensor reads the pin this close (caught it read 16 to 27 mm; it
// already reads about 80 before the drive, so CLAW_CATCH_MM would end it at once)
constexpr std::int32_t FAR_GOT_PIN_MM = 35;
// (2026-12-06, "once it detects it as in it doesn't intake anymore") in farside, with the claw closed and the intake
// running, the intake stops the moment the claw sensor reads the pin within FAR_GOT_PIN_MM (in). Checked every 10 ms
// from stopAsked(), so in every wait loop (the last drive, the turns, the score). false = it intakes on as before
constexpr bool FAR_STOP_INTAKE_WHEN_IN = true;
extern bool pinInWatchOn; // set for farside's run only
void pinInWatch(); // (farside's: stop the intake once the pin is in, below FAR_GOT_PIN_MM)

constexpr int PRELOAD_PUSH_MAX_MS = 1500;

// the drive back ends (HOLD stops it) as soon as the robot is this close to its point
// (chaining it into the pin drive, still moving, with a min speed of 50 was tried twice and taken out)
constexpr float BACK_EXIT_WITHIN_IN = 2;

// levels 1-3 alliance as the autons score them: R2's own heights again, 550, 750, 950 (2026-12-01: they were kept at
// 500, 700, 900 for the autons for a few hours while R2's went up 50 for the driver, then the autons moved up too)
// the driver's alliance heights, +75 on CASCADE_ALLIANCE since 2026-12-03 (625, 825, 1025; pin 4 1175)
constexpr double AUTON_LEVEL1_DEG = subsystems::CASCADE_ALLIANCE[0] + subsystems::DRIVER_ALLIANCE_EXTRA_DEG;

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
// set around goal 2's scores: startScore uses GOAL2_PLACE_DOWN_PCT
extern bool goal2Score;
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

// the lowest the next scoring motion may drive the lift (startScore passes it on)
extern double scoreFloorDeg;
// the next scoring motion only counts a landing at or below this (macros::setPlaceLandBelowDeg; pin 5's)
extern double scoreLandBelowDeg;
// (2026-12-03) a temporary cap, every score in the autons (then goal 2's only) at most pin 6's height (550) for a
// practice field with a wall in the way, was used for test runs that day and removed
// the next scoring motion the old way (macros::setPlaceClassic): the preload's and pin 5's scores (2026-11-29)
extern bool scoreClassic;
// a softer scoring motion: the lift down at SOFT_PLACE_DOWN_PCT and the outtake at SOFT_PLACE_OUTTAKE_PCT, for the
// scores where the pin often bounced out of the cup (pin 1's and pin 6's, 2026-11-30)
extern bool scoreSoft;
constexpr int SOFT_PLACE_DOWN_PCT = 50;    // (AUTON_PLACE_DOWN_PCT, 80, otherwise)
constexpr int SOFT_PLACE_OUTTAKE_PCT = 40; // (100 otherwise) (unused since 2026-11-30: no outtakes)
// after letting go: the preload's and pin 5's wait (scoreNoOuttake), and every other score's (2026-11-30: 300 each before)
constexpr int NO_OUTTAKE_WAIT_MS = 300;
constexpr int SCORE_AFTER_MS = 0;
// the next scoring motion lets go without the outtake afterwards, only its 0.3 s wait (pin 5's, 2026-11-30; no wait
// at all was tried the same day)
extern bool scoreNoOuttake;
// the next score's lift keeps going down after letting go, through its wait (the preload, 2026-12-05)
extern bool scoreDownAfterLetGo;

// (2026-12-03) a slip check ([odocheck] lines: tracking wheels against the drive motors' encoders, each move) was
// tried and removed the same day: no slip seen in 5 runs, and taken out in case it changed anything

// --- steps used more than once ------------------------------------------------------------------------

// Wait for the pose drive to (x, y, theta) that is running now, and end it as soon as the robot has arrived
// (see ARRIVED_*; theta NAN = any heading, for a moveToPoint), or is within `exitWithin` of the point (0 = no early exit). `eachTick` runs every 10 ms
// meanwhile. Prints how long the drive took and why it ended
void waitPose(float x, float y, float theta, float exitWithin = POSE_EXIT_WITHIN_IN, const std::function<void()>& eachTick = nullptr);

// R1's motion (lift down onto the goal, open the claw, outtake 0.3 s), the same code as the driver's R1. Waits
// only until the claw opens: the outtake carries on in the macro task while the robot drives away. (If the
// lift never lands, the macro ends without opening the claw, and this waits for that.)
// waitOuttake: wait for the 0.3 s outtake too, as before
// (2026-12-06) once the claw is told to open the robot stays SCORE_CLAW_OPEN_WAIT_MS before it drives away (the
// lift waits the same in the macro, PLACE_OPEN_WAIT_MS): leaving at once, the claw not open yet, "the arm lifts up
// before the pin ins properly in and it eventually yanks the pins out". 0 = leave at once, as before
constexpr int SCORE_CLAW_OPEN_WAIT_MS = 100; // (0 for one build, 2026-12-07, put back)
void finishScore(bool waitOuttake = false);

// Start R1's motion in the macro task (finishScore() waits for it). Motors 14/16 stop here: the motion owns them
// from now on (it outtakes with them once the claw opens), so nothing else may drive them until it is over
void startScore();

// the next score squares up on a stall (waitPoseThenScore): pushing at SQUARE_UP_PUSH, it turns to the goal's heading
// until within SQUARE_UP_DEG (SQUARE_UP_MAX_MS at most), then scores still pushing until the claw opens
// (SQUARE_UP_PUSH_MAX_MS at most). Pin 1's score (2026-12-03)
extern bool scoreSquareUp;
// the next score: a stall starts it only this close to its point (0 = anywhere, as every score until 2026-12-06).
// Why: skills' preload sometimes scored at the start of its first drive, the pin put down on the floor nowhere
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
extern float scoreStallWithinIn;
// liftDrive: > 0 = the lift starts up this long after the drive starts, not with it (farside, 2026-12-06); 0 = with it
extern int liftDriveLiftDelayMs;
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
                       float pushOnIn = 0, bool stallEndsDrive = false);

// straight back `inches`, opposite to the way the robot faces now. Waits. `once` (if given) runs once, when the
// robot has backed `onceAfterIn` (or at the end, if the drive stopped short of that)
constexpr float BACK_FAST_FROM_IN = 5;
constexpr float BACK_MIN_SPEED = 70; // out of 127 (50 before, 2026-11-30)
extern bool fastBackups; // skills only (set while it runs); farSide's back-ups stay as they were
// the point the last back-up aimed at (driveBack sets it), and the one the back-up before pin 4's grab aimed at
// (thirdPinCycle copies it; back3TargetSet false until then). Pin 5's back-up aims at it: PIN5_BACK_TO_PIN4S_POINT
extern lemlib::Pose lastBackTarget, back3Target;
// `to` set: backs up to that point (steering onto it) instead of `inches` straight back the way the robot faces;
// `inches` then only decides whether it is a fast back-up
// minSpeed: the speed a long back-up keeps to its end (BACK_MIN_SPEED unless given)
void driveBack(float inches, int timeoutMs, const std::function<void()>& once = nullptr, float onceAfterIn = 0,
               float exitWithin = BACK_EXIT_WITHIN_IN, float minSpeed = BACK_MIN_SPEED,
               const lemlib::Pose* to = nullptr);

// Where the last grab's claw closed on a pin it saw (grabPin fills it; valid = false when it closed on a timeout)
struct PinCatch {
    bool valid = false;
    lemlib::Pose pose{0, 0, 0};
    int mm = 0; // the claw sensor's reading then
};
extern PinCatch lastCatch;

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
                      float catchWithinIn = 0, float lead = 0.6);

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
               bool stallEndsDrive = false, float minSpeed = 0);

constexpr float STRAIGHT_IN_KP = 3;        // power per degree off the heading it started on

} // namespace auton
