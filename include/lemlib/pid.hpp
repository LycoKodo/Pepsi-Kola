#pragma once

namespace lemlib {
// How much of the turn PID's integral the steering of a travelling drive uses: 1 = all of it, as it has always been
// (nothing changes); 0 = none, P and D only; between = weaker. Turns on the spot and the settle zones always use all.
// Why it exists: while travelling the steering error is almost always inside the integral window, so the integral
// builds the whole way, and on the robot drives weave slowly left and right (2026-12-02; first noted 2026-11-21).
// Why it is still 1: the testbench (2026-12-02, a 48 in drive with one side 5 % weak, and six curved moves) shows a
// trade, not a fix. At 0 the steering stops changing sign (1-3 changes -> 0-1), but the robot runs 0.8 in off the
// line instead of 0.4, a settled 48 in drive ends 2.7 deg off heading instead of 0.4, and curved moves take up to
// 0.5 s longer (1900 -> 2380 ms); 0.4 is in between. The bench does not show the steady weave seen on the robot, so
// it cannot say which value is right there. Try on the robot first, no upload needed: PID tab, TURN kI 0.25 / 0.10 /
// 0, a DRIVE 48 run at each (a drive only steers, so that kI is this number times 0.25), then set this to match
inline constexpr float DRIVE_STEER_INTEGRAL = 1.0f;

// Side bias for drives (moveToPoint and moveToPose), 2026-12-02. The forward (or backward) power each side gets is
// multiplied by 1 + bias on the LEFT and 1 - bias on the RIGHT, before the steering is added: a side that runs
// slower is given its share more from the start, instead of the robot veering first and the steering then chasing
// it. Positive = the left side gets more. One number for driving forwards, one for backwards. 0 = none, and then
// nothing changes. How to find them: hold A + UP (forwards) or A + DOWN (backwards) in driver control drives 36 in
// with no steering at all and prints how far the robot veered and the number to try ([BIAS] line, controls.cpp);
// set it here, upload, run it again until the heading change is under half a degree. With the bias right the
// steering has no steady error left to push out, so DRIVE_STEER_INTEGRAL can be tried at 0 after it.
// Turns on the spot do not use it. A bias hides a weak or binding side, it does not mend it: if it has to be more
// than about 0.05, look at the drive first. Not yet run on the robot
inline constexpr float DRIVE_BIAS_FORWARD = 0.0f;
inline constexpr float DRIVE_BIAS_BACKWARD = 0.0f;

// Turns on the spot hold the robot's place (turnToHeading and turnToPoint), 2026-12-02. A turn on the spot should not
// move the robot along its own nose at all. While turning, the odometry says how far it has crept forwards or
// backwards since the turn started and how fast it is creeping, and both sides together get, against that,
// TURN_HOLD_KP of power (out of 127) per inch it now is from where the turn started (measured along its nose, so
// what was sideways counts once it has come round) plus TURN_HOLD_KV per in/s of creep, TURN_HOLD_MAX at most.
// Why: one side of the drive has more friction and cannot be mended; turning clockwise the left side covered about
// 30 % less ground than the right, and the robot walked 3.0 in per 180 deg (spin test, 2026-12-02; 0.8 in
// counter-clockwise). It needs no number per side or per direction, and follows the motors as they heat. It cannot
// take out a sideways slide: a tank drive cannot push itself sideways.
// Both 0 = off, and then turns are exactly as they were. The spin test (hold A + X in driver control) shows the
// difference. If the robot shakes back and forth during or at the end of a turn, the numbers are too high.
// 40 and 4 (2026-12-02), from the testbench with the left side 30 % weak (it walks 3.2 in per 180 there, as the robot
// does): 180 deg 3.2 -> 1.6 in, 90 deg 2.2 -> 1.1 in, 45 deg 1.2 -> 0.3 in, the turn 0.06 s longer, the heading as
// exact, no shaking; with even sides nothing changes. More than that gained little (80 and 10: 1.4 in). On the
// robot about half of the walk is sideways, which this cannot take out. Not yet run on the robot
// On the robot (2026-12-02, six spins each, hold A + X): with 40 and 4 a clockwise 180 walked 2.0 in (3.0 without)
// and a counter-clockwise one 0.9 in (1.1), and the heading ended as exact. But it took out only the part along the
// robot's nose at the end of the turn (2.1 -> 0.2 in); the part across it stayed (2.0 in clockwise, and 0.1 -> 0.9
// counter-clockwise), so the six spins' walk all stacked one way, 8.7 in to the left (6.4 left and 8.7 back
// before): to the eye it drifted more. Switched off the same day, the user's call
inline constexpr float TURN_HOLD_KP = 0.0f;
inline constexpr float TURN_HOLD_KV = 0.0f;
inline constexpr float TURN_HOLD_MAX = 60.0f;

// Turn balance, 2026-12-02: in a turn on the spot (turnToHeading and turnToPoint) each side of the drive is sent the
// power IT needs, so both sides run at the same speed and the robot does not walk. It is the usual way (FRC teams
// measure each side of the drive and feed that in; they call it characterising the drive): nothing reacts during
// the turn, the uneven sides are evened out before the robot moves.
// A side going one way is described by two numbers, measured on the robot: the volts it takes before it moves at all
// (kS) and the volts more per motor rpm (kV), so volts = kS + kV x rpm. Four of them: left and right, forwards and
// backwards. For a turn power the library works out the speed the two sides would AVERAGE on it (clockwise: left
// forwards with right backwards), and sends each side the volts its own numbers say it needs for that speed. The
// turn as a whole is as strong as before, so the turn PID's tuning stands; no side is changed by more than
// TURN_BALANCE_MAX_RATIO.
// Why: the PID tab's recorded turns (tune.log, 2026-11-19/20) put the volts for 200 rpm while turning at left
// forwards 7.4, left backwards 7.1, right forwards 6.8, right backwards 6.2: clockwise the two sides in use are 20 %
// apart, counter-clockwise 5 %, and the spin test (hold A + X) walks 3.0 in per clockwise 180 and 1.1 in the other
// way. A rough fit from old runs, so the numbers are measured afresh:
// hold A + LEFT in driver control (controls.cpp) spins the robot in place at four fixed voltages each way, about 7 s,
// prints what each side did, and switches this on with what it measured UNTIL THE PROGRAM RESTARTS. To keep it, put
// the [MEASURE] line's numbers here. Off (as here) = turns are exactly as they were. Not yet run on the robot
struct SideLaw {
        float kS; // volts before the side moves at all
        float kV; // volts more per motor rpm
};
struct TurnBalance {
        SideLaw leftFwd, leftRev, rightFwd, rightRev;
        bool on;
};
inline constexpr TurnBalance TURN_BALANCE_DEFAULT = {{0, 0}, {0, 0}, {0, 0}, {0, 0}, false};
inline constexpr float TURN_BALANCE_MAX_RATIO = 1.3f;
// set the numbers (refused, and left off, if any of them makes no sense) / read them back
void setTurnBalance(const TurnBalance& table);
TurnBalance getTurnBalance();
// the power (out of 127, signed) to send one side in a turn on the spot in place of `power`
float turnBalanced(bool left, float power);

// Turn speed correction, 2026-12-02: the feedback half of the same method (the balance above is the feed-in half).
// In a turn on the spot the two sides should run at the same speed in opposite ways, so their motor speeds should
// add up to nothing; what they do add up to is the robot rolling along its nose. Both sides are sent that many volts
// AGAINST it (so many volts per motor rpm, TURN_SPEED_MAX_V at most), every 10 ms, from the drive motors' own speed
// readings. It follows what the balance's fixed numbers cannot: the gap between the sides grew with the spin speed
// when it was measured (none at 3.5 V, a quarter to a half at 5 to 8 V), and it will move with heat, battery and
// what the lift is carrying. It leaves how hard the turn itself is driven alone, so the turn PID's tuning stands.
// 0 = off, and then turns are exactly as they were. Off at start-up: hold A + RIGHT in driver control switches it
// between off and TURN_SPEED_KP_ON until the program restarts, and the spin test's line says which it was.
// 0.04 V per rpm is about twice what a motor's own speed is worth in volts (a gap is cut to about a third). If the
// robot shakes forwards and backwards in a turn it is too high. In the testbench only so far; not run on the robot
inline constexpr float TURN_SPEED_KP_DEFAULT = 0.0f;
inline constexpr float TURN_SPEED_KP_ON = 0.04f;
inline constexpr float TURN_SPEED_MAX_V = 1.5f;
void setTurnSpeedKp(float voltsPerRpm);
float getTurnSpeedKp();
// the power (out of 127, signed) to ADD to both sides of a turn on the spot, from the two sides' motor rpm
float turnSpeedFix(float leftRpm, float rightRpm);

class PID {
    public:
        /**
         * @brief Construct a new PID
         *
         * @param kP proportional gain
         * @param kI integral gain
         * @param kD derivative gain
         * @param windupRange integral anti windup range
         * @param signFlipReset whether to reset integral when sign of error flips
         *
         * @b Example
         * @code {.cpp}
         * // create a PID
         * PID pid(5, // kP
         *         0.01, // kI
         *         20, // kD
         *         5, // integral anti windup range
         *         false); // don't reset integral when sign of error flips
         * @endcode
         */
        PID(float kP, float kI, float kD, float windupRange = 0, bool signFlipReset = false);

        /**
         * @brief Update the PID
         *
         * @param error target minus position - AKA error
         * @return float output
         *
         * @b Example
         * @code {.cpp}
         * void opcontrol() {
         *     // create a PID
         *     PID pid(5, 0, 20);
         *     // give the pid a test input
         *     // the pid will then return an output
         *     float output = pid.update(10);
         * }
         * @endcode
         */
        float update(float error);

        /**
         * @brief Update the PID for steering while a drive is travelling (moveToPoint and moveToPose before
         * their settle zone): as update(), with the integral's share multiplied by DRIVE_STEER_INTEGRAL
         *
         * @param error target minus position - AKA error
         * @return float output
         */
        float updateSteering(float error);

        /**
         * @brief reset integral, derivative, and prevTime
         *
         * @b Example
         * @code {.cpp}
         * void opcontrol() {
         *     // create a PID
         *     PID pid(5, 0, 20);
         *     // give the pid a test input
         *     // the pid will then return an output
         *     float output = pid.update(10);
         *     // reset the pid
         *     pid.reset();
         * }
         * @endcode
         */
        void reset();

        void setGains(float kP, float kI, float kD) {
            this->kP = kP;
            this->kI = kI;
            this->kD = kD;
        }

        float getKP() const { return kP; }

        float getKI() const { return kI; }

        float getKD() const { return kD; }
    protected:
        // gains (not const so they can be tuned at runtime)
        float kP;
        float kI;
        float kD;

        // optimizations
        const float windupRange;
        const bool signFlipReset;

        float integral = 0;
        float prevError = 0;
        float prevPrevError = 0; // the error two updates ago: the derivative is taken over two samples (pid.cpp)
        bool primed = false; // false until the first update after a reset: that update has no derivative (pid.cpp)

        // update() and updateSteering() share this (pid.cpp)
        float step(float error, float integralScale);
};
} // namespace lemlib