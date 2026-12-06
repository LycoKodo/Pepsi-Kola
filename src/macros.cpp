#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>

#include "main.h"
#include "macros.hpp"
#include "robot-config.hpp"
#include "runlog.hpp"
#include "subsystems.hpp"

using namespace subsystems;

namespace macros {

namespace {

std::atomic<Macro> pending{Macro::None};
std::atomic<bool> running{false};
std::atomic<bool> cancelled{false};
std::atomic<Macro> current{Macro::None}; // the macro running now, for isRunning()

// Which R2 press is next, 1..4: presses 1-3 go to cascade presets 1-3 (the Blocks
// "Height"), press 4 takes the cascade up to CASCADE_L4.
// It stays on 4 after that (no wrap back to preset 1): B starts it over
std::atomic<int> height{1};
// R1's lift-down speed, percent (setPlaceDownPercent): 80 when the driver presses R1, 100 in the autons
std::atomic<int> placeDownPct{100};
// the lowest PlaceRelease goes (setPlaceFloorDeg): reaching it counts as landed
std::atomic<double> placeFloorDeg{NO_PLACE_FLOOR};
// a landing above this doesn't count (setPlaceLandBelowDeg)
std::atomic<double> placeLandBelowDeg{NO_LAND_BELOW};
// PlaceRelease the old way (setPlaceClassic)
std::atomic<bool> placeClassic{false};
// the outtake after letting go, percent (setPlaceOuttakePercent)
std::atomic<int> placeOuttakePct{100};
// how long PlaceRelease outtakes (or, at 0 percent, waits) after letting go, ms (setPlaceAfterMs)
std::atomic<int> placeAfterMs{300};
std::atomic<bool> placeDownAfterLetGo{false}; // setPlaceDownAfterLetGo: the next PlaceRelease only
// where B's reset leaves the lift after homing, for its next run only (setResetLiftDeg); NO_RESET_LIFT = CASCADE_LOAD
constexpr double NO_RESET_LIFT = -1;
std::atomic<double> resetLiftDeg{NO_RESET_LIFT};
// true once homeCascade has zeroed the lift on its bottom stop (liftHomed, 2026-12-06)
std::atomic<bool> liftZeroedOnBottom{false};
// Which heights R2's presets 1-3 use: true = CASCADE_NEUTRAL, false = CASCADE_ALLIANCE (boot)
std::atomic<bool> neutralHeights{false};
// Which LEFT press is next: 1 = cascade to level 1, 2 = level 2 (and every press after it).
// RIGHT starts it over at 1
constexpr int LEFT_LEVELS = 2;
std::atomic<int> leftLevel{1};
// true once R2's 4th press has run (until B): R1 then does unloadFromTop() instead
std::atomic<bool> r2AtFourth{false};
// What X's next press does: true = deploy to X's position, false = stow. Starts true
// because the robot boots with the roller stowed (false made the first X stow it again)
std::atomic<bool> rollerAutoDeploy{true};
// Y was pressed during B's reset: finish taking the cascade down, but send the roller to Y
// instead of stowing it (the driver loop does the rest of Y)
std::atomic<bool> resetToY{false};
// which alliance height Y's next pickup ends at: 0 = L1, 1 = L2, then back to 0 (B leaves it alone)
constexpr int Y_LEVELS = 2;
std::atomic<int> yLevel{0};

pros::Task* task = nullptr;

bool aborted() { return cancelled.load(); }

/** @brief Sleep, but give up early on cancel. @return false if cancelled */
bool wait(int ms) {
    for (int t = 0; t < ms; t += 10) {
        if (aborted()) return false;
        pros::delay(10);
    }
    return !aborted();
}

bool moveTo(pros::AbstractMotor& motor, double target, int velocity = rpm(100)) {
    return spinTo(motor, target, velocity, aborted);
}

// --- the macros. Each mirrors one Blocks "when button pressed" stack --------

// Score (no button: R1 is Unload now). On cancel, rollerTurn is stopped here because nothing else drives it;
// the cascade is left alone because the driver has just taken it over.
// rollerMain keeps spinning out afterwards, as in Blocks (L1/L2 stop it)
void score() {
    rollerMain.move_velocity(-rpm(100));
    if (!wait(1000)) return;
    cascade.move_velocity(rpm(100));
    if (!wait(100)) return;
    rollerTurn.move_velocity(rpm(ROLLER_SPEED_PCT));
    const bool ok = wait(200);
    rollerTurn.brake();
    if (!ok || !wait(800)) return;
    cascade.brake();
}

// R1 after R2's 4th press: roller to X's position, outtake for 0.4 s, then keep
// outtaking while the roller goes up to 600 deg. The outtake stops at the end
void unloadFromTop() {
    constexpr double ROLLER_TO = 600; // rollerTurn position, degrees
    constexpr int OUTTAKE_FIRST_MS = 400;

    if (!moveTo(rollerTurn, ROLLER_DEPLOYED_DRIVER, rpm(ROLLER_SPEED_PCT)) && aborted()) return;
    intake(-100);
    if (!wait(OUTTAKE_FIRST_MS)) return intakeStop();
    rollerAutoDeploy = true; // up high like Y's position: next X goes to X's position
    if (!moveTo(rollerTurn, ROLLER_TO, rpm(ROLLER_SPEED_PCT)) && aborted()) return intakeStop();
    intakeStop();
}

// R1. (After R2's 4th press it does unloadFromTop() instead.) No drop: outtake (like holding L2)
// for 0.3 s, then keep outtaking while the cascade goes up R1_CASCADE_UP from where it is AND the
// roller goes to Y's position (ROLLER_Y), both at once.
// The outtake stops when both have arrived, or straight away if the macro is cancelled
void unload() {
    if (r2AtFourth) return unloadFromTop();
    rollerAutoDeploy = false; // the roller is out after this: next X stows it
    unloadMotion(aborted);
}

// R2. Presses 1-3: cascade to presets 1-3 (alliance or neutral heights), roller to X's
// deployed position, intake on. Press 4 (and every press after it, until B): cascade up to
// CASCADE_L4, nothing else moves; R1 does unloadFromTop() from then on
void cycleHeight() {
    // the count goes up as soon as R2 is pressed, not when the cascade gets there, so
    // quick presses (each one cutting in on the last) step straight up to the level asked for
    // the alliance set has CASCADE_ALLIANCE_COUNT heights, the neutral one CASCADE_PRESETS. Presses
    // past the last height stay there (no CASCADE_L4 step any more)
    const int heights = neutralHeights ? CASCADE_PRESETS : CASCADE_ALLIANCE_COUNT;
    const int step = std::min(height.load(), heights); // swapping sets mid-way can't overrun
    height = std::min(step + 1, heights);

    // only the lift moves: no intake, no roller (R2 used to start the intake and send the roller out)
    moveTo(cascade, neutralHeights ? CASCADE_NEUTRAL[step - 1] : CASCADE_ALLIANCE[step - 1] + DRIVER_ALLIANCE_EXTRA_DEG);
}

// X
void toggleRoller() {
    if (!rollerAutoDeploy) {
        rollerMain.brake();
        if (!homeRoller(aborted)) return;
        rollerAutoDeploy = true;
    } else {
        // rollerMain in at 40% (roller only) the whole way out, and for 1 s after the
        // roller gets there. The timer stops it, so the macro doesn't wait out that second
        rollerMainFor(40, ROLLER_SPIN_MS);
        if (!moveTo(rollerTurn, ROLLER_DEPLOYED_DRIVER, rpm(ROLLER_SPEED_PCT)) && aborted()) return;
        rollerAutoDeploy = false;
        rollerMainFor(40, 1000);
    }
}

// Right
void home() {
    if (!homeRoller(aborted)) return;
    moveTo(cascade, CASCADE_MIN);
}

// B. Cascade all the way down first, and only then stow the roller. If Y is pressed while this
// runs (resetY()), the cascade still goes all the way down but the roller goes to Y, not stowed
// B: drive the lift down until it sits on its bottom stop, then call that 0 degrees. Found by
// stalling (under HOME_STILL_DEG in HOME_STALL_MS, after HOME_SETTLE_MS to get going), not by the
// position reading, so a gear that slipped can't leave it stopping too high or pushing on: every B
// puts 0 back at the real bottom, and R2's heights line up again. Then it goes up to CASCADE_LOAD,
// the loading height (it doesn't wait for that). @return false if cancelled
// both lift motors' own positions, for the [home] and [place] lines (2026-12-03): the lift sometimes doesn't go up in
// the autons, one side seemingly fighting the other; cascade.get_position() reads the first motor only. Flags a gap
// between the two over LIFT_SIDES_GAP_DEG
constexpr double LIFT_SIDES_GAP_DEG = 30;
const char* liftSides() {
    static char text[64];
    const std::vector<double> p = cascade.get_position_all();
    const double a = p.size() > 0 ? p[0] : 0, b = p.size() > 1 ? p[1] : 0;
    std::snprintf(text, sizeof(text), "[lift A %.0f B %.0f%s]", a, b,
                  std::fabs(a - b) > LIFT_SIDES_GAP_DEG ? " SIDES DISAGREE" : "");
    return text;
}
// the higher of the two lift motors' positions (2026-12-03): the landing and homing checks use it, so one motor that
// is stuck or has slipped can't make them think the lift is down while the other side is still up (a run that day:
// A stuck at -128 while B was up at 222, and the score let go at once, "landed" after 150 ms)
double liftHigh() {
    const std::vector<double> p = cascade.get_position_all();
    if (p.empty()) return cascade.get_position();
    return p.size() > 1 ? std::max(p[0], p[1]) : p[0];
}

bool homeCascade() {
    constexpr int HOME_DOWN_PCT = 100; // was 70
    constexpr int HOME_SETTLE_MS = 200;
    constexpr double HOME_STILL_DEG = 2;
    constexpr int HOME_STALL_MS = 100;
    constexpr int HOME_MAX_MS = 4000;

    cascade.move_velocity(-rpm(HOME_DOWN_PCT));
    const double startPos = liftHigh();
    double windowPos = startPos;
    int windowMs = 0;
    for (int t = 0; t < HOME_MAX_MS; t += 10) {
        if (aborted()) {
            cascade.brake();
            return false;
        }
        pros::delay(10);
        const double pos = liftHigh(); // both sides still (was motor A only)
        if (t < HOME_SETTLE_MS || std::fabs(pos - windowPos) >= HOME_STILL_DEG) {
            windowPos = pos; // still moving
            windowMs = 0;
        } else if ((windowMs += 10) >= HOME_STALL_MS) {
            runlog::print("[home] on the bottom, before zeroing: %s\n", liftSides());
            cascade.tare_position_all(); // on the bottom stop: this is 0
            liftZeroedOnBottom = true;
            // then up a little, to the loading height (or, for a driver's B, setResetLiftDeg's height; once only)
            const double setDeg = resetLiftDeg.exchange(NO_RESET_LIFT);
            const double upTo = setDeg >= 0 ? setDeg : CASCADE_LOAD;
            cascade.move_absolute(upTo, rpm(100));
            runlog::print("[home] lift on the bottom after %d ms (read %.0f there): zeroed, up to %.0f\n", t, pos, upTo);
            return true;
        }
    }
    cascade.brake();
    runlog::print("[home] lift never stopped going down in %d ms: NOT zeroed\n", HOME_MAX_MS);
    return true;
}

void resetAll() {
    height = 1;
    r2AtFourth = false;
    rollerAutoDeploy = true;
    resetToY = false;
    if (!homeCascade()) return; // to the real bottom and re-zeroed there. Returns if the driver grabbed the cascade
    if (!resetToY) {
        rollerMain.brake();
        homeRoller([] { return aborted() || resetToY.load(); }); // Y mid-stow stops the stow too
    }
    // Y's move again: a stow cut short by Y braked the roller on its way out
    if (resetToY) rollerTurn.move_absolute(ROLLER_Y, rpm(ROLLER_SPEED_PCT));
}

// LEFT. First press: cascade to level 1 (CASCADE_STEP, R2's first preset). Every press after
// that: level 2. RIGHT starts the count over. Like R2, the count goes up as soon as the press
// is taken, so a quick second press (which cuts in on the first) goes straight to level 2
void cascadeLevel() {
    const int level = leftLevel.load();
    leftLevel = std::min(level + 1, LEFT_LEVELS);
    moveTo(cascade, CASCADE_STEP * level);
}

// No button (was LEFT). Intake on; cascade to the bottom (0 deg) FIRST, and only once it's there the roller
// goes to 55 below the original A position (ROLLER_A_POSITION - 55 = 205); 0.3 s there, then
// the roller goes to X's position. The intake runs the whole time and keeps running after the
// macro ends, until R1 (or L1/L2) stops it
// @return false if cancelled part way (the intake is stopped then)
bool pickUp() {
    if (!pickUpMotion(aborted)) return false;
    rollerAutoDeploy = false; // at X's position: next X stows
    return true;              // intake left running on purpose
}

// Y's pickup: PickUp, then the cascade up to an alliance-goal scoring height. The first Y
// pickup goes to alliance L1, the next to L2, then back to L1, whatever else happens in between
void pickUpY() {
    const int level = yLevel.load();
    yLevel = (level + 1) % Y_LEVELS; // counts as soon as it starts, like R2
    if (!pickUp()) return;
    moveTo(cascade, CASCADE_ALLIANCE[level] + DRIVER_ALLIANCE_EXTRA_DEG); // intake still running
}

// No button (was RIGHT). Outtakes the way R1 does, without R1's drop: outtake for 0.2 s, then keep
// outtaking while the cascade goes to CASCADE_RIGHT AND the roller to X's position, both
// at once. The outtake stops when both have arrived, or straight away if cancelled
void raiseRight() {
    intake(-100);
    if (!wait(UNLOAD_OUTTAKE_FIRST_MS)) return intakeStop();

    rollerTurn.move_absolute(ROLLER_DEPLOYED_DRIVER, rpm(ROLLER_SPEED_PCT)); // starts; moves while the cascade does
    rollerAutoDeploy = false;                                   // at X's position: next X stows
    if (!moveTo(cascade, CASCADE_RIGHT) && aborted()) return intakeStop();
    if (!moveTo(rollerTurn, ROLLER_DEPLOYED_DRIVER, rpm(ROLLER_SPEED_PCT)) && aborted()) return intakeStop(); // instant if already there
    intakeStop();
}

// R1: lower the lift until it can't go further (on a pin/cup, or the bottom stop), then let go (open
// the claw). It's down when the lift stops moving although it is still driven down: under
// PLACE_STILL_DEG in PLACE_STALL_MS, after PLACE_SETTLE_MS to get going (by position: the velocity
// reading is too noisy). Only PLACE_MAX_MS running out stops it WITHOUT opening the claw. (It used
// to stop at CASCADE_MIN without opening, which kept the claw shut on low cups)
void placeRelease() {
    const bool classic = placeClassic.load(); // the old way (setPlaceClassic): the old numbers below
    const int PLACE_SETTLE_MS = classic ? 200 : 150; // was 200 (2026-11-29)
    constexpr double PLACE_STILL_DEG = 2;
    const int PLACE_STALL_MS = classic ? 40 : 20; // was 80, then 150, then 40, then 30 (2026-11-29)
    constexpr int PLACE_MAX_MS = 3000;
    // after letting go, outtake this long: placeAfterMs, 300 unless setPlaceAfterMs changed it (2026-11-30)
    const int PLACE_OUTTAKE_MS = placeAfterMs.load();
    // landing also counts when the lift has slowed to under this share of its full speed down for PLACE_SLOW_MS
    // (from PLACE_SETTLE_MS on): it slows the moment the pin touches the stack. Waiting for it to stand still
    // (PLACE_STILL_DEG) alone let it keep pushing down: pin 4 read lower than pin 3 on the same stack (292 vs 408,
    // 2026-11-29)
    // as sensitive as it can be without the normal tick-to-tick wobble at full speed setting it off (2026-11-29:
    // 0.35, then 0.6; it still pushed down a while after touching)
    constexpr double PLACE_SLOW_FRACTION = 0.8;
    // (2026-12-06) 40: with one reading every release was "landed (slowed)" and the same pin let go at very
    // different heights (pin 1 at 84 to 348, once at 561 only 180 ms in): the lift is often under the share without
    // touching anything, and the pin was let go before it was in
    constexpr int PLACE_SLOW_MS = 40; // four readings in a row (was 30, then 20, then 10 = one reading, 2026-11-29)
    // (2026-12-06) after the claw is told to open the lift stays where it landed this long before going up
    // PLACE_HOLD_UP_DEG: going up at once, with the claw not open yet, pulled the pin back out
    constexpr int PLACE_OPEN_WAIT_MS = 100;
    // where it holds after landing: this far above where it landed, taking up the slack the motor let out after the
    // carriage stopped on the stack (5 still let it drop after letting go, 2026-11-29)
    constexpr double PLACE_HOLD_UP_DEG = 40;

    // R2's next press starts again from the first height, as after B (2026-11-25)
    height = 1;
    const int downPct = classic ? 100 : placeDownPct.load();
    cascade.move_velocity(-rpm(downPct)); // was 50, then 100 (now 80 in autons and driving; 100 classic)
    const double startPos = liftHigh(); // both sides (was motor A only, 2026-12-03)
    runlog::print("[place] starting down from %s\n", liftSides());
    const double floorDeg = placeFloorDeg.load();
    const double landBelowDeg = placeLandBelowDeg.exchange(NO_LAND_BELOW); // this run only
    const bool downAfter = placeDownAfterLetGo.exchange(false); // this run only
    // standing still this long above landBelowDeg lets go anyway (the pin stuck on the goal's rim)
    constexpr int PLACE_HIGH_STALL_MS = 400;
    int highStillMs = 0;
    double windowPos = startPos; // where it was at the start of the current still window
    int windowMs = 0;
    // full speed down, in degrees per 10 ms (green cartridge: 1 rpm = 6 deg/s)
    const double fullDegPerTick = rpm(downPct) * 6.0 / 100.0;
    double lastPos = startPos;
    int slowMs = 0;
    for (int t = 0; t < PLACE_MAX_MS; t += 10) {
        if (aborted()) { // the driver grabbed the lift
            cascade.brake();
            return;
        }
        pros::delay(10);
        const double pos = liftHigh(); // landed only once BOTH sides are down (was motor A only)
        const bool atFloor = pos <= floorDeg; // as low as this score may go: let go here
        const double speed = lastPos - pos; // degrees down this tick
        lastPos = pos;
        slowMs = t >= PLACE_SETTLE_MS && speed < PLACE_SLOW_FRACTION * fullDegPerTick ? slowMs + 10 : 0;
        bool slowed = !classic && slowMs >= PLACE_SLOW_MS;
        if (pos > landBelowDeg) { // too high to count as landed: keep pushing down, unless it is truly stuck there
            const bool still = t >= PLACE_SETTLE_MS && std::fabs(pos - windowPos) < PLACE_STILL_DEG;
            highStillMs = still ? highStillMs + 10 : 0;
            if (!still) windowPos = pos;
            if (highStillMs < PLACE_HIGH_STALL_MS) {
                windowMs = 0;
                continue;
            }
            runlog::print("[place] stuck above %.0f at %.0f for %d ms: letting go there\n", landBelowDeg, pos, highStillMs);
            slowed = true;
        }
        if (!atFloor && !slowed && (t < PLACE_SETTLE_MS || std::fabs(pos - windowPos) >= PLACE_STILL_DEG)) {
            windowPos = pos; // still moving: start the window again from here
            windowMs = 0;
        } else if (atFloor || slowed || (windowMs += 10) >= PLACE_STALL_MS) {
            // landed: hold here, actively (no more going down). brake() alone, with the lift still moving down when the
            // landing was seen, let it carry on down after the claw had let go (2026-11-29): a position target holds
            // it where it landed, PLACE_HOLD_UP_DEG up so it stops pressing on the stack
            if (downAfter) cascade.move_velocity(-rpm(downPct)); // keeps going down through the wait (preload)
            else if (classic) cascade.brake(); // (the old way: brake where it is)
            else cascade.move_absolute(pos, rpm(100)); // held where it landed until the claw is open (2026-12-06)
            setClaw(true);   // ...let go of the pin...
            if (!downAfter && !classic) {
                for (int w = 0; w < PLACE_OPEN_WAIT_MS && !aborted(); w += 10) pros::delay(10);
                cascade.move_absolute(pos + PLACE_HOLD_UP_DEG, rpm(100));
            }
            runlog::print("[place] %s at %.0f (from %.0f) after %d ms: claw opened %s\n",
                        atFloor ? "reached the floor" : slowed ? "landed (slowed)" : "landed", pos, startPos, t,
                        liftSides());
            // ...and outtake with the claw's motors (14 and 16) for PLACE_OUTTAKE_MS
            // (0 percent: no outtake, just the same wait with the motors stopped, setPlaceOuttakePercent)
            // (2026-12-05) going down after letting go (the preload, pin 5): the claw's motors outtake meanwhile
            constexpr int DOWN_AFTER_OUTTAKE_PCT = 100;
            if (downAfter) xMotors.move_velocity(-rpm(DOWN_AFTER_OUTTAKE_PCT));
            else if (placeOuttakePct.load() > 0) xMotors.move_velocity(-rpm(placeOuttakePct.load()));
            else xMotors.brake();
            for (int out = 0; out < PLACE_OUTTAKE_MS && !aborted(); out += 10) pros::delay(10);
            runlog::print("[place] lift at %.0f after the outtake (%s %.0f); outtake was %d%%, claw motors at %.0f rpm "
                        "at its end %s\n", cascade.get_position(), classic ? "old way: braked at" : "held at",
                        classic ? pos : pos + PLACE_HOLD_UP_DEG, placeOuttakePct.load(), xMotors.get_actual_velocity(),
                        liftSides());
            if (downAfter) cascade.brake(); // went down through the wait: stop there
            xMotors.brake();
            return;
        }
    }
    cascade.brake();
    runlog::print("[place] timed out without landing: claw kept closed\n");
}

// Y / A stow (queued from the driver loop, which can't wait for the homing push)
void stowRoller() {
    rollerMain.brake(); // stowing stops the roller, as X's stow does
    rollerAutoDeploy = true;
    homeRoller(aborted);
}

void run(Macro macro) {
    switch (macro) {
        case Macro::Score: score(); break;
        case Macro::CycleHeight: cycleHeight(); break;
        case Macro::ToggleRoller: toggleRoller(); break;
        case Macro::ResetAll: resetAll(); break;
        case Macro::Home: home(); break;
        case Macro::Unload: unload(); break;
        case Macro::StowRoller: stowRoller(); break;
        case Macro::PickUp: pickUp(); break;
        case Macro::PickUpY: pickUpY(); break;
        case Macro::RaiseRight: raiseRight(); break;
        case Macro::CascadeLevel: cascadeLevel(); break;
        case Macro::PlaceRelease: placeRelease(); break;
        case Macro::HomeLift: homeCascade(); break;
        case Macro::None: break;
    }
}

void loop(void*) {
    while (true) {
        if (pending.load() == Macro::None) {
            pros::delay(10);
            continue;
        }
        // busy before the hand-off, so isBusy() is never briefly false while
        // a macro is being picked up (a second press would queue behind it)
        running = true;
        const Macro macro = pending.exchange(Macro::None); // None if cancel() won the race
        cancelled = false;
        current = macro;
        run(macro);
        current = Macro::None;
        running = false;
    }
}

} // namespace

void init() {
    if (task == nullptr) task = new pros::Task(loop, nullptr, "macros");
}

bool request(Macro macro, bool preempt) {
    if (preempt) {
        cancelled = true;
    } else if (isBusy()) {
        return false;
    }
    pending = macro;
    return true;
}

void cancel() {
    pending = Macro::None;
    cancelled = true;
}

bool isBusy() { return running.load() || pending.load() != Macro::None; }

bool resetY() {
    if (!isRunning(Macro::ResetAll)) return false;
    resetToY = true;
    return true;
}

bool isRunning(Macro macro) { return current.load() == macro || pending.load() == macro; }

void resetHeight() { height = 1; }
int nextHeight() { return height.load(); }

void setPlaceDownPercent(int percent) { placeDownPct = percent; }
void setPlaceFloorDeg(double deg) { placeFloorDeg = deg; }
void setPlaceLandBelowDeg(double deg) { placeLandBelowDeg = deg; }
void setPlaceClassic(bool classic) { placeClassic = classic; }
void setPlaceOuttakePercent(int percent) { placeOuttakePct = percent; }
void setPlaceAfterMs(int ms) { placeAfterMs = ms; }
void setPlaceDownAfterLetGo(bool on) { placeDownAfterLetGo = on; }
void setResetLiftDeg(double deg) { resetLiftDeg = deg; }
bool liftHomed() { return liftZeroedOnBottom.load(); }

bool toggleNeutralHeights() {
    const bool now = !neutralHeights.load(); // only the driver loop writes it
    neutralHeights = now;
    return now;
}

void resetLeftLevel() { leftLevel = 1; }

void setXDeploysNext(bool deploy) { rollerAutoDeploy = deploy; }

} // namespace macros
