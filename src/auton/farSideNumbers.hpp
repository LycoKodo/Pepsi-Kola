// Farside's numbers (farSide.cpp; included there only). Inches and degrees; the robot starts at 0, 0 facing 0 deg
// (= +y), clockwise positive. Lift heights in motor degrees. Numbers both routines use are in common.hpp
// (WIGGLE_POWER, WIGGLE_MS and WIGGLE_LAST_MS are there: the skills run's end wiggle uses them too).
// Many FAR_ switches pick between ways that were tried (true / false); the comment by each says which one is in use.
// Several points (FAR_SIDE_*, FAR_MARK2_*, FAR_IN_*, FAR_AFTER_*) come from hand-pushed "teaching runs" (Y marks)
#pragma once

#include "common.hpp"

using namespace auton; // the shared numbers (this header is included by one routine file only)

constexpr int WIGGLE_BACK_MS = 300; // farSide: the back part, longer than the forward (200 to 2026-12-03)
constexpr int WIGGLE_PAUSE_MS = 200; // farSide: stopped this long after the back, before going in again (2026-12-03)
// farSide after the wiggle: straight back this far, then to its first goal lifting to FAR_GOAL1_LIFT_DEG on the
// way, and score there
constexpr float FAR_BACK_IN = 10;
constexpr int FAR_BACK_TIMEOUT_MS = 1000;
// 2026-12-06 (evening), taught by hand (hold A + Y, the robot pushed from its start spot, no run), mark 1: at the
// preload goal the robot stands at (11.89, -14.76) facing 87.3. The two runs before it aimed at (14.5, -14.2, 90)
// and stood at (11.8, -13.4) and (11.9, -13.1) facing 84 when the drive ended, and the push then turned them to 80
// and 76: the same x (the goal stops it there) but 1.4 to 1.7 in to the LEFT of where it was shown ("we approach
// the preload goal way too off"). The drive curves in from the left and has not reached its line when it meets the
// goal: 0.8 to 1.1 in left of it on the robot (0.2 to 0.5 in the simulator, tools/sim, from (0, -4..-10) facing 0).
// So the point is now on the taught line, FAR_GOAL1_PAST_IN beyond the taught spot (the drive has to be still
// pushing when it meets the goal, as before: 14.5 was 2.6 in past 11.9), and FAR_GOAL1_AIM_RIGHT_IN to the right of
// that line, for the miss. The push while scoring holds the taught heading.
// (same day, 22:16 run) the place was right, the way in was not: the drive ended at (11.9, -14.7), on mark 1, but
// facing 82.0, still turning, and the push turned it on to 76.0 and slid it to (13.06, -14.04) ("we don't approach
// the first goal cleanly"). In the simulator that curve (moveToPose from straight back of the start) swings out to
// 139 and is still at 107 deg 5 in from the goal. So now, with FAR_PRELOAD_LINEUP, a straight line in: the back-off
// after the wiggle goes on back to the taught line (y -15.33 at x 0, FAR_BACK_IN's 10 in was y -10), the robot turns
// on the spot to the taught heading with the lift going up, and drives straight along the line into the goal. The
// simulator: facing 87.1 5 in out and 86.7 at mark 1, 0.06 in off the line, at the same time as the curve (2.6 s
// from the end of the wiggle). On a straight line nothing curves in from the left, so FAR_GOAL1_AIM_RIGHT_IN is 0
constexpr bool FAR_PRELOAD_LINEUP = true; // false = back FAR_BACK_IN, then the curve to the goal, as before
constexpr int FAR_LINEUP_BACK_TIMEOUT_MS = 1500; // the 15.3 in back-off: 1.0 s in the simulator
constexpr int FAR_GOAL1_TURN_TIMEOUT_MS = 1300; // as FAR_TURN1_TIMEOUT_MS: an 87 deg turn, 0.9 s in the simulator
// (2026-12-06, "the first preload point is too far right now, make it 3 inches left") the taught point, and with it
// the back-off line and the goal point, moved FAR_GOAL1_LEFT_IN to the robot's left (facing 87.3: left is
// (-0.0471, 0.9989)). 0 = the taught point, 11.89, -14.76
// (2026-12-06, "it doesn't drive all the way in, it drives in after the pin already missed") the preload's score
// starts this far out at most. It was SCORE_EARLY_IN (4): the 22:40 run started it 3.9 in out, the drive stopped as
// the claw opened (3.2 in short, 11.6 deg twisted) and the push came after. 0 = only when the robot stalls on the
// goal (or the drive ends)
constexpr float FAR_PRELOAD_SCORE_EARLY_IN = 0;
// (2026-12-06, "drive it forward before the pin goes down, not after") > 0: the drive to the preload goal ends (or
// stalls on the goal) without scoring, the robot drives in at FAR_PUSH_POWER this long, and only then the lift goes
// down, still pushing. 0 = scoring from inside the drive (FAR_PRELOAD_SCORE_EARLY_IN)
constexpr int FAR_PRELOAD_DRIVE_IN_FIRST_MS = 300;
// (2026-12-07) the same for the last score (the tunnel pin): no score on the way, on the goal it drives in this long
// at FAR_PUSH_POWER, then the lift comes down. 0 = liftDrive's score (starts SCORE_EARLY_IN out), as before
constexpr int FAR_SCORE2_DRIVE_IN_FIRST_MS = 300;
// (2026-12-06, "when grabbing, instead of just going straight forward, push the right drivetrain a bit more") the
// grab's drive into the tunnel ("drives a little") eases its heading this many degrees LEFT over the drive, so the
// right side runs a little faster than the left the whole way. 0 = straight, as before
constexpr float FAR_GRAB_RIGHT_MORE_DEG = 0; // (5 tried for a moment, 2026-12-06)
// (2026-12-06, "just line up and then when it stalls just drive the right side in a bit") once the grab's drive has
// ended (on the pin, stalled, or its time), the left side holds and the right side alone drives in at
// FAR_GRAB_END_RIGHT_POWER for FAR_GRAB_END_RIGHT_MS. 0 ms = none, as before
// (2026-12-06, 23:13: copied from the driver showing it on the sticks: right stick 62-66 for about 550 ms, left
// stick at 0 with the left side coasting (it rolled on at 15-27 rpm), turned 15.6 deg left and went about 2.5 in.
// Was: right 100 for 300 ms with the left side held)
// (2026-12-06, "make the right stronger, it needs to be stronger in auton, like 90% max") 90% of 127; it was 64,
// the driver's stick, which turned it only 1.5 deg against the pin
constexpr int FAR_GRAB_END_RIGHT_POWER = 114; // of 127
constexpr int FAR_GRAB_END_RIGHT_MS = 1000; // (550 before, 2026-12-07: "drive in longer like 1 second"; off for a moment 2026-12-06)
// the routine stops after the turn along the wall, before the drive in (2026-12-06, for a moment). false = runs on
constexpr bool FAR_STOP_BEFORE_DRIVE_IN = false;
// (2026-12-06, "pause it right before the drive in after you turn") the routine stops after the turn back to the
// tunnel, with the claw closed, before the drive into the tunnel ("drives a little"). false = runs on
constexpr bool FAR_STOP_BEFORE_GRAB_DRIVE = false; // (true for a moment, 2026-12-06)
// (2026-12-06, "try just right push only, no drive in") after the turn back to the tunnel: no drive into the tunnel,
// only the right-side push (FAR_GRAB_END_RIGHT_*), with the intake on from its start. false = the drive in, then
// the push
constexpr bool FAR_GRAB_PUSH_ONLY = true;
constexpr bool FAR_GRAB_END_LEFT_COAST = true; // false = the left side held (HOLD) during it
constexpr float FAR_GOAL1_LEFT_IN = 4; // (2026-12-06: 3, then "left 1 more inch")
constexpr float FAR_GOAL1_TAUGHT_X = 11.89f - FAR_GOAL1_LEFT_IN * 0.0471f;
constexpr float FAR_GOAL1_TAUGHT_Y = -14.76f + FAR_GOAL1_LEFT_IN * 0.9989f;
constexpr float FAR_GOAL1_THETA = 87.3; // was 90
constexpr float FAR_GOAL1_PAST_IN = 2.6;
constexpr float FAR_GOAL1_AIM_RIGHT_IN = FAR_PRELOAD_LINEUP ? 0.0f : 1.0f; // (1.0 with the curve)
// the taught line at x = 0: where the back-off ends (x is wherever the wiggle left it, about 0). cot(87.3) = 0.0472
constexpr float FAR_GOAL1_LINE_Y_AT_0 = FAR_GOAL1_TAUGHT_Y - FAR_GOAL1_TAUGHT_X * 0.0472f; // -15.32
// facing 87.3: forward is (sin, cos) = (0.9989, 0.0471), right is (cos, -sin) = (0.0471, -0.9989)
constexpr float FAR_GOAL1_X = FAR_GOAL1_TAUGHT_X + FAR_GOAL1_PAST_IN * 0.9989f + FAR_GOAL1_AIM_RIGHT_IN * 0.0471f; // 14.53 (was 14.5: 2 in forward of 12.5, facing 90)
constexpr float FAR_GOAL1_Y = FAR_GOAL1_TAUGHT_Y + FAR_GOAL1_PAST_IN * 0.0471f - FAR_GOAL1_AIM_RIGHT_IN * 0.9989f; // -15.64 (was -14.2)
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
// (same day, evening) 2 in deeper, 10.46 -> 12.46: after the vertical tracking wheel was fixed (it stuck with the
// intake fully down) the drive in ended at the same pose as in the morning, (9.76, -1.99) against about (9.8, -1.7),
// but "about 2 inch short for the turn" on the field. One run; drive kD went 100 -> 125 the same evening and moved
// this end point about 0.1 in. (Run twice since: "we are still too short")
// (same day, after that) the turn point is now the hand-taught mark 4 (hold A + Y, robot pushed from its start
// spot): (12.75, -1.35) facing 29.8, "having pushed the cup away already", which is where the robot stands after
// its turn. (Mark 2, the drive in before the turn, was (12.11, -3.52) facing 74.1 and mark 5, "intaking the cup",
// (13.23, 0.07) facing 26.2: the three lie on one line, the hand slid the robot along it while turning, which the
// robot cannot do. It turns on the spot, so it turns at mark 4, the one that lines the claw up on the cup.) The two
// runs at 12.46 ended the drive in at (11.74, -1.98) and (11.67, -1.76) facing 84.2, 0.73 and 0.80 in short of the
// point (its early exit, FAR_DRIVE_IN_EXIT_IN), and turned there: 1.0 to 1.1 in short of the mark and 0.4 to 0.6 in
// to its right. 12.46 -> 13.5, so that it ends at about 12.75. Not yet run
constexpr float FAR_IN_X = 13.5; // (2026-12-06: 13.0 tried, "0.5 less": ended at 12.34, "didn't go far enough in"; at 13.5 the 22:40 run ended at 12.79)
// (2026-12-06) this far to the robot's right (facing 86.9, right is (0.0541, -0.9985)): too close to the wall.
// (A 2 in move back made here the same day was dropped for the 10.46 above, pulled from the team's push)
// (same day, evening) 0.25 -> 0 with the taught y below. If it rubs the wall on the way in, this moves it back right
constexpr float FAR_IN_RIGHT_IN = 0;
// 2026-12-03: 0.5 in to the robot's left (facing 86.9 along the wall, left is about +y): -2.25 -> -1.75. X barely
// moves for it (0.03 in), left as it was
// (2026-12-06, evening) mark 4's y, -1.35: 0.5 in closer to the wall than the -1.875 before it (-1.625 and
// FAR_IN_RIGHT_IN 0.25). -1.5 was "too close to the wall" on 2026-12-03, but with the vertical tracking wheel
// sticking: the run-up before this drive goes mostly toward the wall, and a wheel that reads short there puts the
// robot closer to the wall than its pose says. Not yet run
constexpr float FAR_IN_Y = -1.35f - FAR_IN_RIGHT_IN * 0.9985f; // was -2.25; 2026-12-03: -1.5 too close to the wall, -1.75 too far right: halfway (-1.625)
                                   // (-2.625, 1 in further right, tried with the turn to FAR_GRAB_THETA, and undone)
// TEMPORARY (2026-12-03): farSide stops right after the drive in to FAR_IN_*; false = the whole routine again
constexpr bool FAR_STOP_AFTER_DRIVE_IN = false; // (true for a test on 2026-12-03)
// (2026-12-03) after the drive in: turn to FAR_GRAB_THETA, close the claw, go in up to FAR_GRAB_IN (stops when the
// sensor sees the pin), then the rest as before (back to 45, back 15 in, the last goal). false = the pin-out turn
// and the turn back to the tunnel, as before
constexpr bool FAR_GRAB_TURN = false; // (tried 2026-12-03, and undone)
constexpr float FAR_GRAB_THETA = 43; // 53 first (2026-12-03), "turn more": 10 further left (-53 for a moment by mistake)
constexpr float FAR_GRAB_IN = 6; // a guess: the old drive went 5 to 7 in
// the grab after that turn is skills' (grabPin: claw open, intaking, closes when the sensor sees the pin), not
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
// the last score (after the grab) uses the soft scoring motion, as skills' second (lift down at 50%, not 80%);
// false = as before (2026-12-03)
constexpr bool FAR_SCORE2_SOFT = true;
constexpr bool FAR_HOME_LIFT_AFTER_PRELOAD = true;
// the lift height farSide grabs the tunnel pin at: where that homing leaves the lift (2026-12-06). CASCADE_LOAD (90)
// is what it was in a match and in the run that caught the pin; lower it here if the claw is still too high
// (2026-12-06, "make it the taller b height, like the one before changes today") the driver's B as it was this
// morning, CASCADE_LOAD + 200 = 290 (B is 150 above now). subsystems::CASCADE_LOAD (90) before
constexpr double FAR_GRAB_B_EXTRA_DEG = 185; // (200 = 290 first; 2026-12-07 "a tiny bit too high", 15 less: 275)
constexpr double FAR_GRAB_LIFT_DEG = subsystems::CASCADE_LOAD + FAR_GRAB_B_EXTRA_DEG; // see farSide()
// the spin back to FAR_BACK45_THETA before backing out. (2026-12-03: it got stuck in the tunnel, 1.3 s and short of
// 45; false, backing straight out the way it points, was tried for a moment: "won't work")
constexpr bool FAR_BACK45_TURN = true;
// the lift starts up to the last score's height (AUTON_LEVEL1_DEG) as that turn starts, not after the back-off
// (2026-12-03). false = after the back-off, as before
// (2026-12-06, "it backs up and then goes to the point, only start lifting the lift 400 ms after it starts going to
// the point") false, and no lift during the turn to the goal either: FAR_LIFT_AFTER_DRIVE_STARTS_MS
constexpr bool FAR_LIFT_ON_TURN_OUT = false;
// the last score's lift starts up this long after the drive to the goal starts (0 = with the turn to the goal and
// the drive's start, as before)
constexpr int FAR_LIFT_AFTER_DRIVE_STARTS_MS = 200; // (400 first, 2026-12-06: "a bit too late")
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
// (2026-12-06, evening) back to 0 from 127: with any minimum speed LemLib's moveToPose ends the moment it is within
// 7.5 in of the point (moveToPose.cpp, the "close" exit), so the drive ended 7.0 in out after 420 ms and the pin was
// not scored ("over 6 in out"); the simulator gives 7.45 in out at 127 and 0.19 at 0. The push while scoring
// (FAR_PUSH_POWER) is what presses it in
constexpr float FAR_SCORE2_MIN_SPEED = 0; // out of 127: the drive to the last goal (see farSide)
constexpr float FAR_SCORE2_RIGHT_IN = -1; // (2026-12-06: 2, then 1, then 0, then another inch left: 1 in LEFT of the original)
constexpr float FAR_SCORE2_X = 14.9 + FAR_SCORE2_FORWARD_IN * 0.7782f - FAR_SCORE2_RIGHT_IN * 0.6280f;  // sin(128.9)
constexpr float FAR_SCORE2_Y = -8.9 + FAR_SCORE2_FORWARD_IN * -0.6280f - FAR_SCORE2_RIGHT_IN * 0.7782f; // cos(128.9)
constexpr int FAR_SCORE2_BACK_TIMEOUT_MS = 1400; // the 10 in back-ups get 1000
// ---- 2026-12-06 (evening): OUT OF THE TUNNEL BY A WAYPOINT, AND THE CUP SCORED SQUARE ON THE GOAL ----
// Taught by hand (hold A + Y, the robot pushed from its start spot, no run):
//   5  (13.23, 0.07) facing 26.2     intaking the cup
//   6  (-1.27, -9.87) facing 110.0   on the way out: "6 is important, we need to not bump into the goal on our way out"
//   7  (12.89, -16.28) facing 82.1   at the goal again (taken as: where the cup is scored; next to mark 1, the preload's)
// What it replaces ("after taking the cup we mess up the driving and rescoring part"): the spin on the spot in the
// tunnel to FAR_BACK45_THETA, FAR_SCORE2_BACK_IN straight back, a turn and a drive across to FAR_SCORE2_* (16.7, -9.1)
// facing 128.9, a point measured on 2026-12-03 that meets the goal on the slant. The last two runs ended that push
// at (22.8, -13.7) facing 90.0 and (20.9, -12.1) facing 91.6: 6 to 8 in past the point and turned 37 deg by the goal.
// Now: from the grab, backward in a straight line to mark 6 (LemLib turns the robot onto that line as it backs,
// about 28 deg clockwise from the tunnel heading, in place of the 62 deg spin), then, with no turn on the spot in
// between, a curved drive (moveToPose) onto mark 7's line. In the simulator (tools/sim, from the grab at
// (13.5, 3.3) facing 28) the two moves reach the goal in 2.8 s; spin, back, turn and drive took 3.4 s in the last run.
// false = the old way out and the old point.
// (same day, 22:16 run: JAMMED) the back-out to mark 6 started from the grab at (15.04, 2.31) facing 29.1 and in its
// whole 2.5 s moved 0.95 in and turned 4 deg (ended (14.59, 1.48) facing 32.9, 19.5 in from mark 6): turning the
// robot onto that line inside the tunnel is what the spin at full power (FAR_BACK45_*) gets it out of, in 0.5 to
// 0.7 s every time. The drive to the goal then started in the tunnel, ran its 2.5 s and ended 16.4 in out: not
// scored, 15.9 s. Off: out by the spin and the straight back again. The new goal point stays: FAR_SCORE3_ON
constexpr bool FAR_OUT_BY_WAYPOINT = false;
constexpr float FAR_WAY_X = -1.27; // mark 6
constexpr float FAR_WAY_Y = -9.87;
constexpr float FAR_WAY_EXIT_IN = 2; // the back-out ends this close to mark 6 (as the other line-up drives)
constexpr int FAR_WAY_TIMEOUT_MS = 2500; // 17.5 in: 1.2 s in the simulator
constexpr float FAR_WAY_MAX_SPEED = 127; // of 127
// the cup's score: on mark 7's line, FAR_SCORE3_PAST_IN beyond the taught spot and FAR_SCORE3_AIM_RIGHT_IN to the
// right of the line, both as the preload's (FAR_GOAL1_*): this drive also curves in from the left (mark 6 is 8.3 in
// left of the line) and in the simulator meets the goal 0.3 in left of its line, as the preload's does
// (same day, after the 22:16 run) FAR_SCORE3_ON: the cup goes to this point whichever way the robot left the tunnel.
// With the spin and the straight back (FAR_OUT_BY_WAYPOINT false) the drive starts at about (7.9, 0) facing 92
// (the last three runs: (8.89, 1.29) 93.1, (6.91, -1.44) 92.6), and is one curved drive (moveToPose) with no turn on
// the spot first. The simulator, from those three: LemLib's usual lead (0.6) is still turning, facing 112, 2 in
// before mark 7, the robot's front-left corner swinging toward the goal (the old point's runs were turned 37 deg by
// the goal); a lead of 0.8 swings wider first (x 5.9 at the least) and faces 87 2 in before mark 7, 81 at it, the
// taught spot reached 1.9 to 2.0 s after the back-out (the old turn and drive took 1.7 to 2.3 s); 0.9 overshoots
// to 76. A line-up point with turns on the spot (turn, drive, turn, drive) came in square too but took 3.4 to
// 3.6 s, which puts the run over 15 s. AIM_RIGHT: on the line the simulator meets it 0.0 to 0.1 in left; the robot
// missed the preload's curve about 0.6 in further left than the simulator did, half an inch for that
// (2026-12-06, 22:40 run: from the back-out at heading 94.6 the drive with no turn first swung round to 180 and
// ended 15.6 in from the point, so it never scored; "make it like before when it did score at the end") off
constexpr bool FAR_SCORE3_ON = false; // false = FAR_SCORE2_* and the turn to face it, as before
// (2026-12-06, "scoring point is also too far, make same as preload point") moved FAR_SCORE3_LEFT_IN to the robot's
// left, as the preload's (FAR_GOAL1_LEFT_IN; facing 82.1: left is (-0.1374, 0.9905)). 0 = the taught 12.89, -16.28
constexpr float FAR_SCORE3_LEFT_IN = FAR_GOAL1_LEFT_IN;
constexpr float FAR_SCORE3_TAUGHT_X = 12.89f - FAR_SCORE3_LEFT_IN * 0.1374f;
constexpr float FAR_SCORE3_TAUGHT_Y = -16.28f + FAR_SCORE3_LEFT_IN * 0.9905f;
constexpr float FAR_SCORE3_THETA = 82.1;
constexpr float FAR_SCORE3_PAST_IN = 2.6;
constexpr float FAR_SCORE3_AIM_RIGHT_IN = 0.5; // (1.0 from mark 6)
// facing 82.1: forward is (sin, cos) = (0.9905, 0.1374), right is (cos, -sin) = (0.1374, -0.9905)
constexpr float FAR_SCORE3_X = FAR_SCORE3_TAUGHT_X + FAR_SCORE3_PAST_IN * 0.9905f + FAR_SCORE3_AIM_RIGHT_IN * 0.1374f; // 15.53
constexpr float FAR_SCORE3_Y = FAR_SCORE3_TAUGHT_Y + FAR_SCORE3_PAST_IN * 0.1374f - FAR_SCORE3_AIM_RIGHT_IN * 0.9905f; // -16.42
// 0.8: see FAR_SCORE3_ON. (0.6, LemLib's default, from mark 6; lower leads met the goal further left and less square)
constexpr float FAR_SCORE3_LEAD = 0.8;
constexpr int TO_FAR_SCORE3_TIMEOUT_MS = 2500; // the simulator's drive, with nothing in its way, takes 2.5 s to settle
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
// (2026-12-06) the turn to the last goal after the back-up: it crept the last 5-7 deg and ran out its whole 1.3 s
// twice (23:20 and 23:30 runs; 570-810 ms before). Now at FAR_GOAL_TURN_MIN_SPEED at least, ending within
// FAR_GOAL_TURN_EXIT_DEG. Min speed 0 = a normal LemLib turn to within FAR_TURN_EXIT_DEG (2), as before
constexpr int FAR_GOAL_TURN_MIN_SPEED = 50;
constexpr float FAR_GOAL_TURN_EXIT_DEG = 5;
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
// the intake comes on this long into that last drive, once the robot is moving, not before it: started before, it
// shoved the robot about 2 in backward against the pin every time (2026-11-27 traces)
constexpr int FAR_INTAKE_AFTER_MS = 300;
// (2026-12-06, "try grab it instead using open claw") the last move ("drives a little") goes in with the claw OPEN
// and intaking, and closes it once the sensor reads the pin within FAR_GOT_PIN_MM (or the drive ends). The claw
// still closes at the drive in, for the turn. false = closed through the last move, as before
constexpr bool FAR_LAST_GRAB_OPEN = false; // (tried for a moment 2026-12-06, "keep it closed nvm")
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

constexpr int LIFT_DELAY_MS = 500; // the lift starts this long into the drive (was 100)

constexpr float FAR_SCORE2_STALL_WITHIN_IN = 6;

// Qual routine 3, "farside" on the selector since 2026-12-06 ("67james" before; james67b() in the code until
// 2026-12-06) (the default)
// farSide (2026-12-06): the robot keeps driving in, held on theta at PRELOAD_PUSH_POWER, until the scoring motion is
// completely over (PRELOAD_PUSH_MAX_MS at most), as skills' preload. what: for the printout
constexpr bool FAR_PUSH_WHILE_SCORING = true; // false = the drive ends and HOLDs while the lift comes down, as before
// (2026-12-06, "make it drive forward more, keep on driving forward while scoring") farside's push is harder than
// skills' preload push (PRELOAD_PUSH_POWER, 40, which farside used until then)
// (2026-12-06, "make it keep pushing, just send it, drive it forward") full power, and it pushes FAR_PUSH_MIN_MS at
// least even when the score is over sooner (it ended with the score, 0.5 to 0.8 s), PRELOAD_PUSH_MAX_MS at most
constexpr int FAR_PUSH_MIN_MS = 1000;
constexpr int FAR_PUSH_POWER = 127; // (90 before, 60 before that) // out of 127 (60 first, 2026-12-06: "it doesn't push that much")
