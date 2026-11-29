#include "Log.hpp"
#include "Motor.hpp"

namespace Stepper {
namespace Generic {

Motor::Motor(Generic::Generator& generator, uint32_t stepsPerRevolution, float gearRatio)
        : generator_(generator), stepsPerRevolution_(stepsPerRevolution), gearRatio_(gearRatio) {
    stepsPerRevolutionGeared_ = stepsPerRevolution_ * gearRatio_;
    uint8_t microsteps = generator_.driver().getMicrosteps();
    if (microsteps > 1) {
        stepsPerRevolutionGeared_ *= microsteps;
    }
}

bool Motor::run(const MotorTask& task) {
    Generic::Generator::GeneratorTask genTask;
    genTask.velocity = revolutionsToSteps(fabs(task.velocity));
    genTask.acceleration = revolutionsToSteps(fabs(task.acceleration));
    genTask.deceleration = revolutionsToSteps(fabs(task.deceleration));

    if (task.revolutions == 0.0f) {
        // 0 revolutions implies constant velocity mode
        genTask.steps = 0;
        if (task.velocity == 0.0f && generator_.getVelocity() > 0.0f) {
            genTask.direction = generator_.getState().currentDirection;
        } else {
            genTask.direction = getDirection(task.velocity);
        }
    } else {
        uint32_t steps = revolutionsToStepCount(task.revolutions);
        if (steps == 0) {
            if (generator_.isEmergencyStopped()) {
                LOG_ERROR("Cannot run motor: emergency stop is latched");
                return false;
            }
            LOG_DEBUG("Motor move resolves to 0 steps; nothing to do");
            return true;
        }
        genTask.steps = steps;
        genTask.direction = getDirection(task.revolutions, task.velocity);
    }

    return generator_.run(genTask);
}

void Motor::run(float targetVelocity, float acceleration, float deceleration) {
    MotorTask task;
    task.revolutions = 0.0f;
    task.velocity = targetVelocity;
    task.acceleration = acceleration;
    task.deceleration = deceleration;
    run(task);
}

void Motor::run(float revolutions, float targetVelocity, float acceleration, float deceleration) {
    if (revolutions == 0.0f) {
        LOG_DEBUG("Motor relative 0 rev move; nothing to do");
        return;
    }

    MotorTask task;
    task.revolutions = revolutions;
    task.velocity = targetVelocity;
    task.acceleration = acceleration;
    task.deceleration = deceleration;
    run(task);
}

} // namespace Generic
} // namespace Stepper
