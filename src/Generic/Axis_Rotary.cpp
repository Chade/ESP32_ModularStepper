#include <algorithm>
#include <cassert>

#include "Axis_Rotary.hpp"
#include "Log.hpp"

namespace Stepper {
namespace Generic {

RotaryAxis::RotaryAxis(Generic::Motor& motor, float angleDegPerRevolution, bool continuous)
        : Generic::Axis(motor), angleDegPerRevolution_(angleDegPerRevolution), continuous_(continuous) {
    assert(angleDegPerRevolution_ > 0);
    setLimits(0.0f, 360.0f);
}

bool RotaryAxis::run(const RotaryAxisTask& task) {
    if (isEmergencyStopped()) {
        LOG_ERROR("Cannot run RotaryAxis: emergency stop is latched");
        return false;
    }

    if (!task.moveRelative && !isHomed_) {
        LOG_WARN("Cannot move to absolute position because axis is not homed");
        return false;
    }

    if (task.moveRelative && task.angle == 0.0f) {
        // Relative angle == 0 implies constant velocity mode
        if (task.velocity != 0.0f && !isDirectionAllowed(getDirection(task.velocity))) {
            return false;
        }

        Generic::Motor::MotorTask motorTask;
        motorTask.revolutions = 0.0f;
        motorTask.velocity = angleDegToRevolutions(task.velocity);
        motorTask.acceleration = angleDegToRevolutions(fabs(task.acceleration));
        motorTask.deceleration = angleDegToRevolutions(fabs(task.deceleration));
        return motor_.run(motorTask);
    }

    float angle = 0.0f;
    float velocity = fabs(task.velocity);
    float currentAngle = getPosition();
    float targetAngle = currentAngle;

    if (task.moveRelative) {
        angle = task.angle * static_cast<float>(sign(task.velocity));
        targetAngle = currentAngle + angle;
    }
    else {
        targetAngle = task.angle;
        angle = targetAngle - currentAngle;
    }

    if (angle == 0.0f || motor_.revolutionsToStepCount(angleDegToRevolutions(angle)) == 0) {
        LOG_DEBUG("RotaryAxis move resolves to 0 steps; nothing to do");
        return true;
    }

    if (!isDirectionAllowed(getDirection(angle, velocity))) {
        return false;
    }

    if (!isHoming_ && isHomed_ && !continuous_) {
        if (targetAngle < minLimit_) {
            LOG_WARN("Target angle %.2f deg is below minimum angle %.2f deg", targetAngle, minLimit_);
            angle = std::min(0.0f, minLimit_ - currentAngle);
            if (angle == 0.0f || motor_.revolutionsToStepCount(angleDegToRevolutions(angle)) == 0) {
                return false;
            }
        }
        else if (targetAngle > maxLimit_) {
            LOG_WARN("Target angle %.2f deg is above maximum angle %.2f deg", targetAngle, maxLimit_);
            angle = std::max(0.0f, maxLimit_ - currentAngle);
            if (angle == 0.0f || motor_.revolutionsToStepCount(angleDegToRevolutions(angle)) == 0) {
                return false;
            }
        }
    }

    Generic::Motor::MotorTask motorTask;
    motorTask.revolutions = angleDegToRevolutions(angle);
    motorTask.velocity = angleDegToRevolutions(velocity);
    motorTask.acceleration = angleDegToRevolutions(task.acceleration);
    motorTask.deceleration = angleDegToRevolutions(task.deceleration);
    return motor_.run(motorTask);
}

void RotaryAxis::run(float targetVelocity, float acceleration, float deceleration) {
    RotaryAxisTask task;
    task.angle = 0.0f;
    task.velocity = targetVelocity;
    task.acceleration = acceleration;
    task.deceleration = deceleration;
    task.moveRelative = true;
    run(task);
}

void RotaryAxis::run(float angle_deg, float targetVelocity, float acceleration, float deceleration) {
    if (angle_deg == 0.0f) {
        LOG_DEBUG("RotaryAxis relative 0 deg move; nothing to do");
        return;
    }

    RotaryAxisTask task;
    task.angle = angle_deg;
    task.velocity = targetVelocity;
    task.acceleration = acceleration;
    task.deceleration = deceleration;
    task.moveRelative = true;
    run(task);
}

void RotaryAxis::fastStop(float deceleration_deg_s2) {
    motor_.fastStop(angleDegToRevolutions(fabs(deceleration_deg_s2)));
}

void RotaryAxis::setFastStopDeceleration(float deceleration_deg_s2) {
    motor_.setFastStopDeceleration(angleDegToRevolutions(fabs(deceleration_deg_s2)));
}

float RotaryAxis::getFastStopDeceleration() const {
    return revolutionsToAngleDeg(motor_.getFastStopDeceleration());
}

} // namespace Generic
} // namespace Stepper
