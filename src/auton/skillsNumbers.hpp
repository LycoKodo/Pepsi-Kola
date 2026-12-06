// The skills routine's numbers (skills.cpp; included there only). The close side match routine is the same routine.
// Inches and degrees; the robot starts at 0, 0 facing 0 deg (= +y), clockwise positive. Lift heights in motor
// degrees. Numbers both routines use (scoring, stall checks, L1's grab, the level heights) are in common.hpp.
//
// They are in the order they were added, which is roughly the route's order. Find a step's numbers by prefix:
//   START_*, PRELOAD_*, GOAL_*           the start and the preload's score on goal 1
//   BACK_*, RESET_AFTER_*                backing off a goal (and B's reset on the way)
//   PIN_*, PIN1_*, PIN12_*, GOAL2_*      pin 1, scored on goal 1 from the side (facing 90)
//   PIN2_*, GOAL3_*                      pin 2, scored on goal 1 from the front (facing 180)
//   BACK3_*, PIN3_*, PIN34_*, PIN4_*,    pins 3 and 4 from the match loader, scored on goal 1 from the front
//   GOAL4_*, LEVEL4_*
//   PIN5_*                               pin 5 from the loader
//   GOAL5_*                              goal 2 (by the loader): pins 5 to 8 score there. The comments call it "goal 2"
//   PIN6_*, PIN68_*, LOADER_*            pins 6 to 8: off goal 2, back to the loader, grab, back to goal 2
//   STRAIGHT_IN_*                        the straight grab held on 90 (pins 3, 4, 6 to 9)
//   PIN9_*, END_*                        pin 9 and the end
//   TEST_*, STOP_*, PIN5_TEST_*          test switches (PIN5 TEST, stops part way): false in a real run
// GOAL_, GOAL2_, GOAL3_ and GOAL4_ are four ways onto the SAME goal (goal 1, next to the start). "The third-pin spot"
// is the match loader.
#pragma once

#include "common.hpp"

using namespace auton; // the shared numbers (this header is included by one routine file only)

// at the start: toggleB turns this far, motor degrees
constexpr double START_TOGGLE_DEG = 360;
constexpr int END_WIGGLE_FIRST_BACK_MS = 200; // skills' end wiggle: a back this long before its first forward (2026-12-06; 350 tried for a moment)
// (2026-12-07, "the first forward doesn't go far enough") the end wiggle's first forward, after that back. WIGGLE_MS
// (200) before; the second back and the last forward are unchanged
constexpr int END_WIGGLE_FIRST_FORWARD_MS = 500; // (300 first, 2026-12-07: still not far enough)
// (2026-12-07) the second back and the last forward, longer: in the run with 500 above the second back (200) still
// moved the robot +3.35 in FORWARD (it was still rolling from the forward before it) and the last forward (400) only
// +1.12 in. WIGGLE_MS (200) and WIGGLE_LAST_MS (400) before
constexpr int END_WIGGLE_SECOND_BACK_MS = 400;
constexpr int END_WIGGLE_LAST_FORWARD_MS = 550;

// first goal: drive here, lifting on the way, and score
constexpr float GOAL_X = -13.77; // (2026-12-07: -13.27, then 0.5 in left; facing 0, left is -x)
constexpr float GOAL_Y = 20.1; // (2026-12-07: 20.6, then 0.5 in back; facing 0, back is -y)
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
// lift height on the way to the goal, motor degrees (tried: level 1, 440; half of level 1, 220)
constexpr double TO_GOAL_LIFT_DEG = 300 + STARTUP_ZERO_OFFSET_DEG; // (300 before the startup re-zero, 2026-12-04)
// skills' preload: the lift starts later (2026-12-06: "lift a bit later"); farSide keeps LIFT_DELAY_MS
constexpr int PRELOAD_LIFT_DELAY_MS = 700;
// (2026-12-06) skills leaves the wall with a swing chained into the drive to the first goal. That drive begins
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
// pin 5's turn to 90 jammed against the wall (2026-12-06; the note is at its use in skills): more than this far off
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
constexpr float PIN5_CREEP_FROM_X = 2;    // (0 before, 2026-12-07: creep 2 in shorter) about 4 in before where the right spot was (x 3.6-4.3 by the odometry)
// 32 (2026-11-30): at 25 the creep was so slow its normal speed was near PIN5_TOUCH_RPM: once it "touched" 4 in early
// (x 1.5, no pin), once it never felt the loader at all
// pin 5: the lift keeps going down (and outtakes) through the 0.3 s after letting go, as the preload. false = off
constexpr bool PIN5_DOWN_AFTER_LET_GO = false;
constexpr double PIN5_LIFT_OFF_FLOOR_DEG = 60; // pin 5's grab: this far above the bottom (2026-12-05: 20 still dragged; 40, then 60)
constexpr int PIN5_CREEP_POWER = 45;      // out of 127, about 35% (32 before, 2026-12-07: faster creep)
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
// (2026-12-07) the turn at goal 2's side (about 135 deg, clockwise) at this speed at least (of 127), ending within
// GOAL5_SIDE_TURN_EXIT_DEG; the drive in after it steers onto the goal's line itself. 0 = a normal LemLib turn ending
// within GOAL5_FAST_TURN_EXIT_DEG (3), as before
constexpr int GOAL5_SIDE_TURN_MIN_SPEED = 50;
constexpr float GOAL5_SIDE_TURN_EXIT_DEG = 3; // (5 for one build, 2026-12-07)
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
constexpr bool GOAL5_SIDE_BACK_CHAINED = true; // (false 2026-12-04 to 12-07: "too risky to chain"; true again 2026-12-07 to try)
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

// pins 3, 4 and 5: from this long after the claw opens, close it as soon as the sensor sees
// something (within CLAW_CATCH_MM), even mid-drive, and end the drive there. The other pins wait for the point
constexpr std::uint32_t PIN3_CATCH_AFTER_MS = 250;
// (2026-12-06, pin 1 "is off and you pick it up at an angle ... like the middle of a curved motion") pin 1's own,
// shorter range for the early catch. The drive to pin 1 is a curve that is only straight for its last stretch (in
// the simulator, tools/sim --move pose from the back-up spot: 10 deg off -45 at 10 in out, 6 at 8 in, 2 at 6 in,
// under 1 from 5 in), so a catch further out than that closes the claw and ends the drive mid-curve, as the two
// 7.2 in ones above did. Every real pin 1 catch in docs/logs came 2.0-3.1 in out. Pin 2 keeps PIN12_CATCH_WITHIN_IN:
// its real catches came up to 8 in out. (4 in for both pins was tried 2026-11-29, above)
constexpr float PIN1_CATCH_WITHIN_IN = 5;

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
constexpr int PIN4_STALL_WAIT_MS = 600; // (300 before; 2026-12-07 "pin 4, make it so that before scoring it waits")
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
constexpr int GOAL2_LIFT_PCT = 60; // (50 tried 2026-12-04)

// pins 3 and 4 (the third goal, on top of the stack): the scoring motion lets go here at the lowest, instead of
// driving the lift all the way down when it misses the stack (it read 380-392 landing on it; it went down to 11-21
// beside it, 2026-11-29). (The previous pin's score height as the floor, for pins 3, 4, 7 and 8, with the last 150
// deg down at 35% speed, was tried 2026-11-29 and taken out: it stopped scoring)
constexpr double STACK_PLACE_FLOOR_DEG = 300; // pins 3 and 7
// pin 5's score (the first on goal 2, empty): a landing only counts at or below this lift height (2026-12-03: it let
// go at 91, the pin on the rim). A guess, not yet measured: the [place] line shows where it lets go.
// macros::NO_LAND_BELOW = as before
// (2026-12-07) off: no other score uses such a limit, and goal 2 with the pin in stops the lift at 31-44, so every
// pin 5 score sat out the 400 ms stuck timer (7 of 7 logged). 20 before
constexpr double PIN5_LAND_BELOW_DEG = macros::NO_LAND_BELOW;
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

// (2026-12-06, later) 10 -> 6, the user: "the robot is very close to the goal. 10 inch is like a decent amount". All
// 11 logged preload scores started 3.8 to 4.0 in out (the robot meets the goal about 4 in before its point); in
// tools/sim the robot 10 in out is still turned 22 deg and doing 26 in/s, at 6 in out 10 deg and 18 in/s. 6 leaves
// 2 in for a goal that sits closer on another field: nearer than that and the robot would push on it and never score.
// The "not getting anywhere" check (SCORE_STUCK_*) is held to the same limit now: it used its own 10 in
constexpr float PRELOAD_STALL_WITHIN_IN = 6;
constexpr bool PIN1_SQUARE_UP = false; // false = pin 1 scores where it stalls, as before
// (2026-12-06) skills' preload squares up on the first goal before it scores (the same square-up, 0.4 s at most).
// The user: "it always misaligns on the first goal". The robot touches the goal about 4 in before its point, and
// LemLib turns to the final heading only inside its last 7.5 in, so it has about 3.5 in to straighten: the eight
// logged first scores stalled between 4.1 deg right and 5.4 deg left of the goal's heading, and the one at 5.4 left
// (docs/logs/spin_tune_1206.log) missed. The push after it (PRELOAD_PUSH_POWER) does hold the heading, but only once
// the lift is already coming down. false = scores where it stalls, as before
constexpr bool PRELOAD_SQUARE_UP = true;
// (2026-12-07, "for scoring the preload, it sometimes doesn't reach the point properly") the preload's score starts
// this far out at most. It was SCORE_EARLY_IN (4): the last two runs started 4.0 in out and the drive ended 1.9 and
// 2.2 in short as the claw opened. 0 = only once the robot stalls on the goal (then the square-up, then the score),
// as farside's preload
constexpr float PRELOAD_SCORE_EARLY_IN = SCORE_EARLY_IN; // (0 tried for a moment 2026-12-07, not run: "no, it just doesn't line up")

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

// turnToPoint that ends once within FAST_TURN_EXIT_DEG of facing (x, y), instead of waiting for LemLib to settle
// (200-500 ms): for turns followed by a move to a pose, which corrects the rest (pins 1-4's turns to their goals,
// 2026-11-30)
constexpr float FAST_TURN_EXIT_DEG = 3;

// The lift rides on its bottom stop while the robot backs off a goal and turns round, and comes up to the loading
// height (CASCADE_LOAD) only as the drive in to the pin starts (2026-12-02). Before, B's reset took it straight back
// up to CASCADE_LOAD and it rode there. The intake hangs on the lift on rubber bands: on the stop it cannot swing.
// Pins 3 to 9 only: pins 1 and 2 start their grab while B's reset is still running, and stay as they were.
// false = as before. Not yet run on the robot
constexpr bool LIFT_DOWN_WHILE_DRIVING = true;
// skills' grab height (2026-12-04): the driver's B height (CASCADE_LOAD + B_LIFT_EXTRA_DEG in controls.cpp, 295)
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
constexpr bool PIN34_LINEUP_SMOOTH = true; // (2026-12-07: tried, "try smooth version"; false before)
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

// The point goal 2's drive in aims at: with GOAL5_SIDE_FACE, GOAL5_SIDE_IN + GOAL5_PAST_CONTACT_IN straight ahead
// along GOAL5_SIDE_THETA from where the turn ended (past where the goal stops the robot, so it ends on that stall), no
// final heading (theta NAN: a straight moveToPoint); otherwise (GOAL5_X, GOAL5_Y) facing GOAL5_DRIVE_THETA
// (2026-12-04) pins 5-8 drive in to this fixed point facing GOAL5_FIXED_THETA (the user's), instead of a point measured
// from wherever the turn ended. false = measured from the turn, as before
constexpr bool GOAL5_FIXED_POINT = true;
constexpr float GOAL5_FIXED_X = -31.7;
constexpr float GOAL5_FIXED_Y = 46.9;
constexpr float GOAL5_FIXED_THETA = 225;

// (2026-12-04) the drive in to goal 2 (pins 5-8) without the odometry: from the turn, straight forward GOAL5_IN_IN held
// on the heading it turned to (inertial sensor), lifting to liftDeg; the score starts when it gets there or stalls on
// the goal (as liftDrive's stall check), pushing gently on (GOAL5_IN_PUSH_POWER) until the claw opens. false = a
// LemLib drive to goal5Target() (liftDrive)
constexpr bool GOAL5_STRAIGHT_IN = true;
// TEMPORARY (2026-12-04): skills stops after pin 5's score and the drive back to the loader after it (the back-up off
// goal 2, the turn to 90, the drive to the loader), just before pin 6's grab: pins 6-9 and the end don't run. (It
// stopped after pin 5's turn toward goal 2, then after its score, before that.) false = the whole routine
constexpr bool STOP_AFTER_PIN5_TURN = false;
constexpr float GOAL5_IN_IN = 7;
constexpr int GOAL5_IN_POWER = 90;       // out of 127 (first guess)
constexpr int GOAL5_IN_PUSH_POWER = 30;  // while scoring
constexpr int GOAL5_IN_TIMEOUT_MS = 1500;
constexpr int GOAL5_IN_PUSH_MAX_MS = 1500;
constexpr float GOAL5_IN_KP = 3; // power per degree off (as the straight grabs, STRAIGHT_IN_KP)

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
// (2026-12-07) the straight back goes to a fixed x on the field instead of a fixed distance (PIN9_BACK_IN, now the
// fallback when PIN9_BACK_TO_FIXED_X is false). A run whose pin 9 grab missed and pushed on to x 14 backed its 45 in
// from there and ended at x -44.8 instead of about -59: the end score went in 14 in off its line.
// The robot rolls on about PIN9_BACK_ROLL_IN after the motors let go: with PIN9_BACK_IN 45 it travelled 57-60 in
// (three runs), so the motors stop that much before PIN9_BACK_TO_X
constexpr bool PIN9_BACK_TO_FIXED_X = false; // (true for one build, 2026-12-07: swapped back)
constexpr float PIN9_BACK_TO_X = -59;  // where it should end: the two good runs ended at -59.2 and -58.6
constexpr float PIN9_BACK_ROLL_IN = 13;
constexpr int PIN9_BACK_POWER = 127;       // out of 127 (110 before, 2026-12-07: "faster when not close to the point")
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
// (2026-12-07, "speed up the end turn") the 180 deg turn before the last drive at END_TURN_MIN_SPEED at least (of
// 127), ending within END_TURN_EXIT_DEG (the straight drive after it holds 180 itself). It took about 0.9 s. 0 = a
// normal LemLib turn ending within FAST_TURN_EXIT_DEG (3), as before
constexpr int END_TURN_MIN_SPEED = 50;
constexpr float END_TURN_EXIT_DEG = 5;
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
constexpr int END_IN_POWER = 127;          // out of 127 (100 before, 2026-12-07: "make it faster")
constexpr int END_IN_END_POWER = 60;       // eased down to over the last END_IN_EASE_IN of END_IN_MAX_IN
constexpr float END_IN_EASE_IN = 8; // (20 before, 2026-12-04: held 100 longer)
constexpr int END_IN_RAMP_PER_TICK = 10;   // 0 to 127 in ~0.13 s (6 before, 2026-12-07)
constexpr int END_IN_TIMEOUT_MS = 3000;

// TEST (2026-11-30): true = skills starts at pin 4's goal point and runs from pin 5's back-up on (place the robot
// there, as if it had just scored pin 4). false = the whole routine
constexpr bool TEST_FROM_PIN4_GOAL = false;
// 2026-11-30: true = skills stops right after pin 5's grab (and its wait); its score and pins 6-8 don't run
constexpr bool STOP_AFTER_PIN5_GRAB = false; // (true: the "pin 5 try" path below instead, 2026-11-30)
// and instead, after pin 5's grab, tries this way toward goal 2, then stops (2026-11-30)
constexpr float PIN5_TRY_BACK_IN = 20;
constexpr int PIN5_TRY_BACK_TIMEOUT_MS = 1500;
constexpr float PIN5_TRY_THETA = 225;
constexpr float PIN5_TRY_X = -30;
constexpr float PIN5_TRY_Y = 45;
constexpr int PIN5_TRY_TIMEOUT_MS = 2500;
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
// TEMPORARY: skills stops after pin 5's grab, holding it at the loader (2026-12-03, to measure points)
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
