#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"

void lemlib::Chassis::turnToPoint(float x, float y, int timeout, TurnToPointParams params, bool async) {
    params.minSpeed = std::abs(params.minSpeed);
    this->requestMotionStart();
    // were all motions cancelled?
    if (!this->motionRunning) return;
    // if the function is async, run it in a new task
    if (async) {
        pros::Task task([&]() { turnToPoint(x, y, timeout, params, false); });
        this->endMotion();
        pros::delay(10); // delay to give the task time to start
        return;
    }
    float targetTheta;
    float deltaX, deltaY, deltaTheta;
    float motorPower;
    float prevMotorPower = 0;
    float startTheta = getPose().theta;
    // the place hold (TURN_HOLD_KP / TURN_HOLD_KV, pid.hpp): where the turn started, the pose one update ago, and
    // how fast the robot is creeping along its own nose, smoothed
    const Pose holdAt = getPose();
    Pose holdPrev = holdAt;
    float holdSpeed = 0;
    bool settling = false;
    std::optional<float> prevRawDeltaTheta = std::nullopt;
    std::optional<float> prevDeltaTheta = std::nullopt;
    std::uint8_t compState = pros::competition::get_status();
    distTraveled = 0;
    Timer timer(timeout);
    angularLargeExit.reset();
    angularSmallExit.reset();
    angularPID.reset();

    // main loop
    while (!timer.isDone() && !angularLargeExit.getExit() && !angularSmallExit.getExit() && this->motionRunning) {
        // update variables
        Pose pose = getPose();
        pose.theta = (params.forwards) ? fmod(pose.theta, 360) : fmod(pose.theta - 180, 360);

        // update completion vars
        distTraveled = fabs(angleError(pose.theta, startTheta, false));

        deltaX = x - pose.x;
        deltaY = y - pose.y;
        targetTheta = fmod(radToDeg(M_PI_2 - atan2(deltaY, deltaX)), 360);

        // check if settling
        const float rawDeltaTheta = angleError(targetTheta, pose.theta, false);
        if (prevRawDeltaTheta == std::nullopt) prevRawDeltaTheta = rawDeltaTheta;
        if (sgn(rawDeltaTheta) != sgn(prevRawDeltaTheta)) settling = true;
        prevRawDeltaTheta = rawDeltaTheta;

        // calculate deltaTheta
        if (settling) deltaTheta = angleError(targetTheta, pose.theta, false);
        else deltaTheta = angleError(targetTheta, pose.theta, false, params.direction);
        if (prevDeltaTheta == std::nullopt) prevDeltaTheta = deltaTheta;

        // motion chaining
        if (params.minSpeed != 0 && fabs(deltaTheta) < params.earlyExitRange) break;
        if (params.minSpeed != 0 && sgn(deltaTheta) != sgn(prevDeltaTheta)) break;

        // calculate the speed
        motorPower = angularPID.update(deltaTheta);
        angularLargeExit.update(deltaTheta);
        angularSmallExit.update(deltaTheta);

        // cap the speed
        if (motorPower > params.maxSpeed) motorPower = params.maxSpeed;
        else if (motorPower < -params.maxSpeed) motorPower = -params.maxSpeed;
        if (fabs(deltaTheta) > 20) motorPower = slew(motorPower, prevMotorPower, angularSettings.slew);
        if (motorPower < 0 && motorPower > -params.minSpeed) motorPower = -params.minSpeed;
        else if (motorPower > 0 && motorPower < params.minSpeed) motorPower = params.minSpeed;
        prevMotorPower = motorPower;

        infoSink()->debug("Turn Motor Power: {} ", motorPower);

        // move the drivetrain
        // hold the robot's place (TURN_HOLD_KP / TURN_HOLD_KV, pid.hpp, 2026-12-02): a turn on the spot should not
        // move the robot. Both sides together push against (a) how far it now is from where the turn started,
        // measured along the way it faces at this moment (what was sideways comes round to forwards as it turns),
        // and (b) how fast it is creeping along its nose, smoothed. Both 0 = off (plus 0: nothing changes)
        float hold = 0;
        if (TURN_HOLD_KP != 0 || TURN_HOLD_KV != 0) {
            const float facing = degToRad(pose.theta);
            const float away = (pose.x - holdAt.x) * std::sin(facing) + (pose.y - holdAt.y) * std::cos(facing);
            const float step = (pose.x - holdPrev.x) * std::sin(facing) + (pose.y - holdPrev.y) * std::cos(facing);
            holdPrev = pose;
            holdSpeed += 0.3f * (step * 100 - holdSpeed); // in/s (the loop runs every 10 ms), smoothed over about 30 ms
            hold = std::fmax(-TURN_HOLD_MAX,
                             std::fmin(TURN_HOLD_MAX, -(TURN_HOLD_KP * away + TURN_HOLD_KV * holdSpeed)));
        }
        // each side gets the power it needs for the two to run at the same speed (turn balance, pid.hpp,
        // 2026-12-02). Off = the power as it is
        // and both sides together push against the robot rolling along its nose, read from the drive motors' own
        // speeds (turn speed correction, pid.hpp, 2026-12-02). Off = plus 0
        float speedFix = 0;
        if (getTurnSpeedKp() != 0) {
            float leftRpm = 0, rightRpm = 0;
            const std::vector<double> leftAll = drivetrain.leftMotors->get_actual_velocity_all();
            const std::vector<double> rightAll = drivetrain.rightMotors->get_actual_velocity_all();
            for (const double v : leftAll) leftRpm += v / leftAll.size();
            for (const double v : rightAll) rightRpm += v / rightAll.size();
            speedFix = turnSpeedFix(leftRpm, rightRpm);
        }
        drivetrain.leftMotors->move(turnBalanced(true, motorPower + hold) + speedFix);
        drivetrain.rightMotors->move(turnBalanced(false, -motorPower + hold) + speedFix);

        pros::delay(10);
    }

    // stop the drivetrain
    drivetrain.leftMotors->move(0);
    drivetrain.rightMotors->move(0);
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
    this->endMotion();
}