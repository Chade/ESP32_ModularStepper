#include <algorithm>
#include <cassert>

#include "Axis_Linear.hpp"
#include "Log.hpp"

namespace Stepper {
namespace Generic {

LinearAxis::LinearAxis(Generic::Motor& motor, float distanceMmPerRevolution)
        : Generic::Axis(motor), distanceMmPerRevolution_(distanceMmPerRevolution) {
    assert(distanceMmPerRevolution_ > 0.0f);
}

bool LinearAxis::run(const LinearAxisTask& task) {
    if (isEmergencyStopped()) {
        LOG_ERROR("Cannot run LinearAxis: emergency stop is latched");
        return false;
    }

    if (!task.moveRelative && !isHomed_) {
        LOG_WARN("Cannot move to absolute position because axis is not homed");
        return false;
    }

    if (task.moveRelative && task.position == 0.0f) {
        // Relative position == 0 implies constant velocity mode
        if (task.velocity != 0.0f && !isDirectionAllowed(getDirection(task.velocity))) {
            return false;
        }

        Generic::Motor::MotorTask motorTask;
        motorTask.revolutions = 0.0f;
        motorTask.velocity = mmToRevolutions(task.velocity);
        motorTask.acceleration = mmToRevolutions(fabs(task.acceleration));
        motorTask.deceleration = mmToRevolutions(fabs(task.deceleration));
        return motor_.run(motorTask);
    }

    float distance = 0.0f;
    float velocity = fabs(task.velocity);
    float currentPos = getPosition();
    float targetPos = currentPos;

    if (task.moveRelative) {
        distance = task.position * static_cast<float>(sign(task.velocity));
        targetPos = currentPos + distance;
    }
    else {
        targetPos = task.position;
        distance = targetPos - currentPos;
    }

    if (distance == 0.0f || motor_.revolutionsToStepCount(mmToRevolutions(distance)) == 0) {
        LOG_DEBUG("LinearAxis move resolves to 0 steps; nothing to do");
        return true;
    }

    if (!isDirectionAllowed(getDirection(distance, velocity))) {
        return false;
    }

    if (!isHoming_ && isHomed_) {
        if (targetPos < minLimit_) {
            LOG_WARN("Target position %.2f mm is below minimum limit %.2f mm", targetPos, minLimit_);
            distance = std::min(0.0f, minLimit_ - currentPos);
            if (distance == 0.0f || motor_.revolutionsToStepCount(mmToRevolutions(distance)) == 0) {
                return false;
            }
        }
        else if (targetPos > maxLimit_) {
            LOG_WARN("Target position %.2f mm is above maximum limit %.2f mm", targetPos, maxLimit_);
            distance = std::max(0.0f, maxLimit_ - currentPos);
            if (distance == 0.0f || motor_.revolutionsToStepCount(mmToRevolutions(distance)) == 0) {
                return false;
            }
        }
    }

    Generic::Motor::MotorTask motorTask;
    motorTask.revolutions = mmToRevolutions(distance);
    motorTask.velocity = mmToRevolutions(velocity);
    motorTask.acceleration = mmToRevolutions(task.acceleration);
    motorTask.deceleration = mmToRevolutions(task.deceleration);
    return motor_.run(motorTask);
}

void LinearAxis::run(float targetVelocity, float acceleration, float deceleration) {
    LinearAxisTask task;
    task.position = 0.0f;
    task.velocity = targetVelocity;
    task.acceleration = acceleration;
    task.deceleration = deceleration;
    task.moveRelative = true;
    run(task);
}

void LinearAxis::run(float distance_mm, float targetVelocity, float acceleration, float deceleration) {
    if (distance_mm == 0.0f) {
        LOG_DEBUG("LinearAxis relative 0 mm move; nothing to do");
        return;
    }

    LinearAxisTask task;
    task.position = distance_mm;
    task.velocity = targetVelocity;
    task.acceleration = acceleration;
    task.deceleration = deceleration;
    task.moveRelative = true;
    run(task);
}

void LinearAxis::fastStop(float deceleration_mm_s2) {
    motor_.fastStop(mmToRevolutions(fabs(deceleration_mm_s2)));
}

void LinearAxis::setFastStopDeceleration(float deceleration_mm_s2) {
    motor_.setFastStopDeceleration(mmToRevolutions(fabs(deceleration_mm_s2)));
}

float LinearAxis::getFastStopDeceleration() const {
    return revolutionsToMm(motor_.getFastStopDeceleration());
}

} // namespace Generic
} // namespace Stepper
