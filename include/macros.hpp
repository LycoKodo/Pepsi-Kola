#ifndef MACROS_HPP
#define MACROS_HPP

/**
 * @file macros.hpp
 * @brief Multi-step driver macros, ported from the Blocks project.
 *
 * Macros contain waits, and the driver loop must never wait, so they run on
 * one dedicated task. One macro runs at a time:
 *
 *   - request() while another macro is running is ignored (returns false),
 *     unless preempt is true, in which case the running one is cancelled first.
 *   - cancel() stops the running macro at its next wait. Teleop calls it when
 *     the driver takes the cascade manually, so a macro never fights the stick.
 *
 * | Button | Macro          | What it does                                         |
 * |--------|----------------|------------------------------------------------------|
 * | R1     | Unload         | outtake 0.3s, then outtake while cascade up 75 +     |
 * |        |                | roller to 550 (Y) together (no drop first). After    |
 * |        |                | R2's 4th press: roller to 340, outtake 0.4s, to 600  |
 * | (none) | Score          | roller out 1s, cascade up 0.9s, flick rollerTurn     |
 * |        |                | (was R1)                                             |
 * | R2     | CycleHeight    | presses 1-3: cascade presets 1-3 + roller deployed   |
 * |        |                | (roller holds if cascade up + roller already out).   |
 * |        |                | Alliance 490/800/1080 (boot) or neutral 600/900/1190|
 * |        |                | hold A 1s to swap. Press 4 on: cascade to 1390 only  |
 * | X      | ToggleRoller   | stow roller + arm auto-deploy  /  deploy roller,     |
 * |        |                | rollerMain 40% the whole way and 1s after            |
 * | B      | ResetAll       | presets back to 1, arm auto-deploy, everything home  |
 * |        |                | (Y during it: cascade still down, roller to Y)       |
 * | LEFT   | PickUp         | intaking: cascade to 0, THEN roller to 205; 0.3s     |
 * |        |                | there, then roller to X                               |
 * | RIGHT  | RaiseRight     | outtake 0.2s, then keep outtaking while cascade to   |
 * |        |                | 240 + roller to X                                    |
 * | (none) | Home           | roller stowed, cascade home (no button)              |
 */
namespace macros {

enum class Macro { None, Score, CycleHeight, ToggleRoller, ResetAll, Home, Unload, StowRoller, PickUp, RaiseRight, CascadeLevel, PickUpY, PlaceRelease,
                   HomeLift }; // HomeLift: B's lift homing only (to the bottom, zeroed, up to CASCADE_LOAD); the roller
                               // is not touched. For the autons (2026-12-03)

/** @brief Start the macro task. Call once, in initialize() */
void init();

/** @brief Queue a macro. @return false if ignored because one is already running */
bool request(Macro macro, bool preempt = false);

/** @brief Stop the running macro, if any, at its next wait */
void cancel();

/** @brief True while a macro is queued or running */
bool isBusy();

/**
 * @brief Y pressed: if B's reset is running, let it finish taking the cascade down but send the
 * roller to Y instead of stowing it. @return false if no reset is running (do Y as usual)
 */
bool resetY();

/** @brief True while `macro` is queued or running */
bool isRunning(Macro macro);

/** @brief Next R2 preset goes back to 1 (the Blocks "Height = 1") */
void resetHeight();
// R2's next height step (1 = its first height), for the Y press print
int nextHeight();

/**
 * @brief How fast R1's PlaceRelease drives the lift down, percent, from its next run on. Driver control's R1 sets
 * 80, the autons 100 (src/controls.cpp, src/auton/)
 */
void setPlaceDownPercent(int percent);
/**
 * @brief The lowest PlaceRelease drives the lift, motor degrees, from its next run on: reaching it counts as landed
 * (stop, open the claw, outtake), so it never goes all the way down beside a goal it missed. NO_PLACE_FLOOR = none
 * (driver control's R1 sets that)
 */
constexpr double NO_PLACE_FLOOR = -1e9;
void setPlaceFloorDeg(double deg);
/**
 * @brief PlaceRelease from its next run on: a landing (the lift slowing or standing still) only counts once the lift
 * is at or below `deg`, motor degrees. If it stands still above that for PLACE_HIGH_STALL_MS it lets go anyway, so a
 * pin stuck on a goal's rim is still let go. NO_LAND_BELOW = no such limit (2026-12-03, pin 5)
 */
constexpr double NO_LAND_BELOW = 1e9;
void setPlaceLandBelowDeg(double deg);
/**
 * @brief PlaceRelease the way it was before 2026-11-29, from its next run on: full speed down, landing only once the
 * lift stands still (200 ms settle, 40 ms still), then brake() and let go. false = today's (the autons pick it per
 * score; driver control's R1 sets false)
 */
void setPlaceClassic(bool classic);
/**
 * @brief PlaceRelease's outtake speed after letting go, percent, from its next run on (100 normally; the autons soften
 * it for scores where the pin bounced out of the cup; driver control's R1 sets 100)
 */
void setPlaceOuttakePercent(int percent); // 0 = no outtake, just the 0.3 s wait
/**
 * @brief How long PlaceRelease outtakes (or, at 0 percent, waits) after letting go, ms, from its next run on. 300
 * normally; the autons set 0 for scores that leave as soon as the claw opens (2026-11-30)
 */
void setPlaceAfterMs(int ms);
// the next PlaceRelease only: after letting go, the lift keeps going down through the wait (placeAfterMs) instead of
// holding where it landed (the preload's score, 2026-12-05)
void setPlaceDownAfterLetGo(bool on);
/**
 * @brief The next B reset (ResetAll) only: after homing, take the lift up to `deg` instead of CASCADE_LOAD; the one
 * after goes to CASCADE_LOAD again. Driver control's B sets it before each press (2026-12-01); skills() sets 0 for
 * the resets before pins 3 to 9, the lift staying on the bottom until the grab (src/auton/skills.cpp, 2026-12-02).
 * A negative `deg` clears it
 */
void setResetLiftDeg(double deg);
/**
 * @brief true once the lift has been driven onto its bottom stop and zeroed there since the program started (B's
 * reset; the start-up one counts). false: its zero is still where the lift sat at power-on, which today's boots
 * found 126 to 272 deg above the bottom. That happens when the program starts while field control holds the robot
 * disabled: the start-up reset is skipped (controls.cpp), so only in a match (2026-12-06)
 */
bool liftHomed();
/** @brief Swap R2's heights between neutral and alliance goal (A held 1 s). @return true = neutral now */
bool toggleNeutralHeights();
/** @brief Next LEFT press goes back to cascade level 1 (RIGHT) */
void resetLeftLevel();
/**
 * @brief The driver moved the roller outside a macro: set what X's next press does.
 * @param deploy true: next X deploys (roller stowed, or at the A position).
 *               false: next X stows (roller fully out, e.g. after UP)
 */
void setXDeploysNext(bool deploy);

} // namespace macros

#endif // MACROS_HPP
