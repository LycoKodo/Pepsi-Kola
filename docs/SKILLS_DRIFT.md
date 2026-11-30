# Skills run (`james_67`): odometry drift 35 to 40 s in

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
   run `james_67`. Y stops a test run at once.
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
