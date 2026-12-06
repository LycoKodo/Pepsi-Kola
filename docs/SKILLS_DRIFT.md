# Skills run (`closeSide`): odometry drift 35 to 40 s in

For the Claude session working with whoever has the robot. Written 2026-12-01 by the session on the other
laptop, which has no logs of the skills runs. **The cause is not known yet. The job now is to capture runs, not
to fix anything.**

## What is asked of you

1. Help your user run the capture below and save the log where it can be committed.
2. Read the log yourself and add what you find to the bottom of this file.
3. Commit and push the log and this file when your user says so, so the other laptop can read them.

**Teach as you go.** Your user wants to be able to run a capture alone next time, not only get through this one:

- One step at a time. For each step say what to do, why it is done, and what goes wrong if it is skipped (for
  example: the robot stays still at boot because the inertial sensor calibrates then, and a sensor calibrated
  while moving slides for the whole run). Wait until they say the step is done before giving the next.
- On an error, explain what it means before giving the fix (the common one: `pros mu` or `pros terminal` cannot
  open the port because the other is still running).
- When the runs are done, show them the lines from "What to read in the log" in their own log and say what each
  one tells, rather than only reading them yourself.
- Finish with a short checklist they can keep for doing a capture on their own.

Until the log exists, please do not:

- retune goal or pin points to chase the drift (every new point hides it for one run and moves it for the next);
- change turn directions to "cancel" it (see "The turn pairing" below);
- change anything under `src/lemlib` or the odometry numbers in `src/robot-config.cpp`. Any change there moves
  where every tuned point in the routine lands. Say what you would change and why, here, instead.

## The capture

Only one program can hold the robot's serial port: stop `pros terminal` before `pros mu`, and never leave a
`pros` process running in the background.

1. Tape round the robot at its start spot, so it can be put back exactly.
2. Controller plugged into the laptop. `pros mu`. The robot must be completely still while the program starts
   (the inertial sensor calibrates then).
3. `pros terminal --output docs/logs/skills_drift.log`
   (not `auton*.log` in the project folder: those names are ignored by git).
4. Leave the robot still for 5 s (the drift watch needs a still second to measure), then hold A + press B to
   run `closeSide`. Y stops a test run at once.
5. Three full runs, back on the tape each time, the terminal left running throughout. After each run, ask your
   user: which pin it went wrong at, which way the robot was off (left, right, short, too far) and by about how
   many inches. Write those down in this file, by run. The log cannot tell where the robot really was.
6. One more run, stopped with Y right after pin 5's grab. Then the robot is pushed by hand back onto the start
   tape, wheels on the floor, never lifted, and Y is **tapped** once (holding Y for 1 s zeroes the pose and
   throws the measurement away). The `[MARK]` line should read x 0, y 0, theta 0; what it reads instead is the
   drift at that point of the run, split into x, y and heading.
7. Wait 10 s after the last run before Ctrl+C: PROS writes the file in chunks.

## What to read in the log

| Line | What it tells |
|---|---|
| `[imu] boot check: heading creeps N deg/s` | The sensor's creep at boot. Under 0.5 passes as "fine", which is far too loose: a good sensor reads under 0.02 |
| `[auton] heading creep standing still before this run: N deg/s` | New (2026-12-01). The creep just before the run. `0.000` exactly means it was never measured (the robot was not still for a second). 0.1 deg/s is 4 deg by 40 s, about 3 in off over the 40 in drive to goal 2 |
| `pin 5: ... touched the loader at x N` | The loader does not move: this x should be the same every run. Its spread from run to run is the x drift by 35 s |
| `stalled ... at (x, y)` / `scoring started ... stalled at (x, y)` | The same for the goals: each goal's stall point should repeat, run to run and, at goal 2, pin to pin within a run |
| `back to goal 2: heading ...` | The headings through each trip to goal 2 |
| `pin 6-8: straight in N in held on 90 ...` | How far each grab had to drive: if it grows pin by pin beyond the pins sitting deeper, x is drifting |
| `[MARK] ... x= y= theta=` | The return-to-start reading (step 6) |

How the three candidates would show:

- **Inertial sensor creep:** the creep lines read well above 0.02; the return-to-start `theta` is off by degrees;
  misses grow with time, the same way every run.
- **Error added by every turn:** creep lines fine; the stall point at goal 2 walks steadily in one direction from
  pin 5 to pin 8, about the same in every run; return-to-start `theta` near 0 but x or y off.
- **Knocks (stalling into the loader and the goals):** stall points jump rather than walk, and differ between
  runs. Note that the tracking wheel code absorbs a sensor dropout silently (`trackingWheel.cpp`,
  `getDistanceTraveled`), so a glitch on a knock leaves no line in the log.

## The turn pairing: an untested assumption in the routine

`backOntoGoal5Line` and `wallPinCycle` turn clockwise to goal 2 and counter-clockwise back, with comments saying
each cycle then nets 0 turning and the odometry's per-turn sideways error cancels. That has not been shown.

- On 2026-11-23 the pose moved about 0.6 in per powered turn, and that was never fixed.
- The inertial sensor is read at its default 10 ms; the tracking wheels at 5 ms. If the per-turn error comes
  from the inertial reading arriving later than the wheels, a calculation of LemLib's update step (the robot
  spinning exactly on its tracking centre, heading 5 to 10 ms late) gives: one 180 turn moves the pose 0.26 to
  0.51 in sideways; **clockwise then counter-clockwise adds, 0.5 to 1.0 in per cycle; two turns the same way
  cancel.** This is a calculation, not a robot result, and the sign does not obviously match the misses noted in
  `autons.cpp` ("still too far left"), so treat it as one candidate.
- The notes in `autons.cpp` record a sideways miss at the loader with both arrangements that were tried (about
  1.5 in per cycle with both turns counter-clockwise; "too far left" with the pairing). So neither cancelled it.

## Fixes being considered (none written)

- Creep: tighten the drift limits in `src/imuwatch.cpp` so a creeping sensor is recalibrated or the run refused.
- Turns or knocks: put the pose back each cycle from something fixed the robot touches. The stall against goal 2
  and the loader touch both give x (first contact of the run sets the reference, later ones go back onto it).
  The pin anchor (`PIN_ANCHOR_ON`) was the same idea on a reference that moves: each pin sits deeper in the
  loader than the last.
- Sideways at the loader has nothing to touch: that needs the sensor timing fixed in the library (which shifts
  every tuned point a little) or a side distance sensor reading the wall.

## Results

(Add here: date, the three runs' notes from your user, what the lines above read, the `[MARK]` reading.)

### 2026-12-01 capture (robot laptop), log `docs/logs/skills_drift.log`

Code: this branch at 300094e plus the robot laptop's changes since (goal 2 always pushes on to a stall,
`GOAL5_ALWAYS_PUSH`; driver-only lift heights). Boot creep 0.014 deg/s.

**Run 1** (55.5 s; creep before the run -0.001 deg/s). User: pins 3 and 4 about 2 in too far right; goal 2's
scores about 2 in too far right; everything else fine.
Log:
- pin 5 touched the loader at x 4.6 (0.9-2.6 in earlier runs today).
- Goal 2's stalls (the robot against the goal) at x -24.4, -22.5, -19.3, -18.4 for pins 5-8 (the goal's point is
  -35; earlier runs stalled at -33 to -35), heading at the stall 14.7, 9.8, 23.2, 22.7 deg clockwise of 270. The
  pins still landed on the goal (lift landings normal), so the pose was 10-17 in off in x there, growing pin by pin.
- The turn toward goal 2 after backing out: +107, +143, +128, +136 deg (73-100 in earlier runs).
- Straight-in grabs: pins 3/4 15.0, 14.5 in; pins 6-8 16.9, 16.2, 17.0; pin 9 15.5 (7.7-11.4 in earlier runs).
- Pin 9 "backed 58.7 in" for a 47 in back-up, ending at (-50.2, 45.2).

**Run 2** (not in the log: the terminal froze on its serial error at 17:16, before the run). User: goal 2's scores
all fine; pins 3 and 4 too far right (no distance given).
In runs 1 and 2 pin 8 waited about 2.5 s at goal 2 before scoring: its slow zone (the last 8 in at speed 50) waits
without watching for a stall, and the pose read 16.7 in out while the robot was already against the goal. Pin 8's
slow zone was taken out after run 2 (it now drives in as pins 5-7 do); runs from here on have that change.

**Run 3** (55.6 s; creep before the run -0.000 deg/s; pin 8 without its slow zone). User: pins 2, 3 and 4 at
their goal (-11.5, 22-26, facing 180) too far right; goal 2's scores all fine.
Log:
- Pins 3/4 straight in 17.0 and 18.1 in; pins 6-8 18.5, 19.1 (hit its 19 in limit, sensor 180 mm, closed anyway),
  18.8; pin 9 17.7.
- Pin 5 never touched the loader: gave up creeping at x 7.2 (4.6 in run 1; 0.9-2.6 in the 2026-11-30 runs).
- Goal 2's stalls at x -24.1, -24.7, -23.2, -22.8 (run 1: -24.4 growing to -18.4; 2026-11-30: -33 to -35).
- Turns toward goal 2 after backing out: +112, +115, +129, +125.
- Pin 9 "backed 61.1 in" for 47.

Reading runs 1 and 3 together: from pin 5 on, the pose's x reads about 10 in more (toward the loader) than in
the 2026-11-30 runs at the same physical places: the loader touch at +4.6/+7.2 instead of about +2, goal 2's
stall at about -24 instead of -34, so loader-to-goal-2 measures about 29-31 in instead of about 37. Facing 180 at
pins 2-4's goal, x too large puts the robot to its right, which is what the user saw. Not yet known: whether the
field (loader, goal 2) was set up in the same place as on 2026-11-30, or whether something on the robot changed.

**Run 4** (17:30): failed part way, the drive motors overheated; the terminal also froze during it (restarted
17:31:45), so the log has only part of it. Not used. The return-to-start `[MARK]` run (step 6) is still to do.
(Also in the log, lines 963-1024: a run started about 17:21 that ended 7.7 s in when the program was re-uploaded
for the pin 8 change. Not used.)

Code changes on the robot laptop after the capture (2026-12-01): pin 8's slow zone out (above); the autons' lift
heights for levels 1-3 up 50 to R2's 550, 750, 950 and pin 4 at 1100 (was 1050). The score heights changed, no
points or turns.

**Notes from the user (2026-12-01, after the capture):**
- The field was set up the same way as for the 2026-11-30 runs, but it was a different field. Different conditions
  (tiles, grip, how the loader and goals sit) could explain part of the ~10 in difference in x against those runs.
- The turn pairing: after the routine was changed to turn one way to goal 2 and the other way back
  (counter-clockwise to the loader, clockwise to the goal), goal 2's scores seemed to drift a lot less than before.
  This is what the user saw on the robot on 2026-11-30, not a measurement; it is the opposite of what the
  calculation in "The turn pairing" above predicts, so it is worth checking against a log with each arrangement.
- The `[MARK]` return-to-start run (step 6) was not done: the user had no field or robot after the runs.
