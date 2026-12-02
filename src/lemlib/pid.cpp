#include <cmath>
#include "pid.hpp"
#include "util.hpp"

namespace lemlib {
// Turn balance (pid.hpp, 2026-12-02)
namespace {
TurnBalance turnBalance = TURN_BALANCE_DEFAULT;

// the speed (motor rpm) a side runs at on `volts`
float lawSpeed(const SideLaw& law, float volts) { return volts > law.kS ? (volts - law.kS) / law.kV : 0; }

bool lawOk(const SideLaw& law) { return law.kV > 0.001f && law.kV < 1 && law.kS >= 0 && law.kS < 6; }
} // namespace

void setTurnBalance(const TurnBalance& table) {
    turnBalance = table;
    if (!(lawOk(table.leftFwd) && lawOk(table.leftRev) && lawOk(table.rightFwd) && lawOk(table.rightRev)))
        turnBalance.on = false;
}

TurnBalance getTurnBalance() { return turnBalance; }

// Turn speed correction (pid.hpp, 2026-12-02)
namespace {
float turnSpeedKp = TURN_SPEED_KP_DEFAULT;
} // namespace

void setTurnSpeedKp(const float voltsPerRpm) { turnSpeedKp = voltsPerRpm > 0 ? voltsPerRpm : 0; }

float getTurnSpeedKp() { return turnSpeedKp; }

float turnSpeedFix(const float leftRpm, const float rightRpm) {
    if (turnSpeedKp == 0) return 0;
    const float rolling = (leftRpm + rightRpm) / 2; // + = the robot is rolling forwards along its nose
    const float volts = std::fmax(-TURN_SPEED_MAX_V, std::fmin(TURN_SPEED_MAX_V, -turnSpeedKp * rolling));
    return volts * 127.0f / 12.0f;
}

float turnBalanced(const bool left, const float power) {
    if (!turnBalance.on || power == 0) return power;
    const bool fwd = power > 0;
    // in a turn the left side going forwards works with the right side going backwards, and the other way round
    const SideLaw& mine = left ? (fwd ? turnBalance.leftFwd : turnBalance.leftRev)
                               : (fwd ? turnBalance.rightFwd : turnBalance.rightRev);
    const SideLaw& other = left ? (fwd ? turnBalance.rightRev : turnBalance.rightFwd)
                                : (fwd ? turnBalance.leftRev : turnBalance.leftFwd);
    const float volts = std::fabs(power) * 12.0f / 127.0f;
    // the speed the two sides would average on this power, and the volts this side needs to run at it
    // (never faster than the slower of the two can go on all 12 V: at full power the stronger side is held back to
    // it, or the two would be uneven again there)
    const float speed = std::fmin((lawSpeed(mine, volts) + lawSpeed(other, volts)) / 2,
                                  std::fmin(lawSpeed(mine, 12.0f), lawSpeed(other, 12.0f)));
    float out = speed > 0 ? mine.kS + mine.kV * speed : volts; // (neither side would move: left alone)
    out = std::fmax(volts / TURN_BALANCE_MAX_RATIO, std::fmin(volts * TURN_BALANCE_MAX_RATIO, out));
    const float scaled = std::fmin(127.0f, out * 127.0f / 12.0f);
    return fwd ? scaled : -scaled;
}

PID::PID(float kP, float kI, float kD, float windupRange, bool signFlipReset)
    : kP(kP),
      kI(kI),
      kD(kD),
      windupRange(windupRange),
      signFlipReset(signFlipReset) {}

float PID::update(const float error) { return step(error, 1.0f); }

float PID::updateSteering(const float error) { return step(error, DRIVE_STEER_INTEGRAL); }

// integralScale: 1 for update() (times 1 changes nothing, so update() gives what it always gave)
float PID::step(const float error, const float integralScale) {
    // First update after a reset: there is no previous error yet. prevError was 0, so the derivative read a jump
    // from 0 to the whole error: kD * error / 2 for two updates. On a moveToPose that starts 45 deg off that was
    // several times full power for 20 ms, a twitch at the start of every motion (testbench, 2026-11-20). Start
    // the history at this error instead, so the derivative starts at 0
    if (!primed) {
        prevError = error;
        prevPrevError = error;
        primed = true;
    }

    // calculate integral
    integral += error;
    if (sgn(error) != sgn((prevError)) && signFlipReset) integral = 0;
    if (fabs(error) > windupRange && windupRange != 0) integral = 0;
    // scale 0: nothing is kept, so nothing is carried into the next update() either
    if (integralScale == 0) integral = 0;

    // calculate derivative: the average change per loop over the last TWO loops, not just the last one.
    // Why: a sensor that refreshes slower than the loop (the V5 rotation sensor's default is 20 ms, the
    // loops run every 10 ms) hands the same position to two loops in a row. A one-sample difference then
    // reads 0, double, 0, double..., and the motion code's slew limit turns that into "no braking at
    // all" until its 7.5 in settle zone (seen on the robot 2026-11-19: full power until 7.4 in from the
    // target at any speed, and kD had no effect). Over two samples every difference spans one refresh,
    // so the value is steady. With fresh data every loop it is the same slope, 5 ms later
    const float derivative = (error - prevPrevError) / 2;
    prevPrevError = prevError;
    prevError = error;

    // calculate output
    return error * kP + integral * kI * integralScale + derivative * kD;
}

void PID::reset() {
    primed = false;
    integral = 0;
    prevError = 0;
    prevPrevError = 0;
}
} // namespace lemlib