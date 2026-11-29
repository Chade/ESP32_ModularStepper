#ifndef STEPPER_MOTOR_HPP
#define STEPPER_MOTOR_HPP

#include <cmath>

#include "Generator.hpp"
#include "Helper.hpp"
#include "StopController.hpp"

namespace Stepper {
namespace Generic {

class Motor : public IStoppable {
public:
    Motor() = delete;
    explicit Motor(Generic::Generator& generator, uint32_t stepsPerRevolution = 200, float gearRatio = 1.0);
    virtual ~Motor() = default;

    struct MotorTask {
        float revolutions = 0.0;
        float velocity = 0.0;
        float acceleration = 0.0;
        float deceleration = 0.0;
    };

    uint32_t revolutionsToStepCount(float revolutions) const {
        return static_cast<uint32_t>(std::llround(revolutionsToSteps(fabs(revolutions))));
    };

    bool run(const MotorTask& task);
    void run(float targetVelocity, float acceleration, float deceleration);
    void run(float revolutions, float targetVelocity, float acceleration, float deceleration);
    
    void stop() {
        generator_.stop();
    };

    bool pause() override {
        return generator_.pause();
    };

    bool resume() override {
        return generator_.resume();
    };

    bool isPaused() const {
        return generator_.isPaused();
    };

    void fastStop() override {
        generator_.fastStop();
    };

    void fastStop(float deceleration) override {
        generator_.fastStop(revolutionsToSteps(fabs(deceleration)));
    };

    void setFastStopDeceleration(float deceleration) {
        generator_.setFastStopDeceleration(revolutionsToSteps(fabs(deceleration)));
    };

    float getFastStopDeceleration() const {
        return stepsToRevolutions(generator_.getFastStopDeceleration());
    };

    void emergencyStop(bool disableDriver = false) override {
        generator_.emergencyStop(disableDriver);
    };

    bool clearEmergencyStop(bool enableDriver = false) override {
        return generator_.clearEmergencyStop(enableDriver);
    };

    bool isEmergencyStopped() const {
        return generator_.isEmergencyStopped();
    };

    uint32_t getStepsPerRevolution() const {
        return stepsPerRevolution_;
    };
    
    float getGearRatio() const {
        return gearRatio_;
    };

    float getVelocity() const {
        return stepsToRevolutions(generator_.getVelocity());
    };

    float getRevolutions() const {
        return stepsToRevolutions(static_cast<float>(generator_.getPositionSteps()));
    };

    void setRevolutions(float revolutions) {
        generator_.setPositionSteps(static_cast<int64_t>(std::llround(revolutionsToSteps(revolutions))));
    };

    State getState() const {
        return generator_.getState().currentState;
    };

    bool waitForState(State state, uint32_t timeout_ms = UINT32_MAX) {
        return generator_.waitForState(state, timeout_ms) == state;
    };

    Generic::Generator& generator() {
        return generator_;
    };
    
    const Generic::Generator& generator() const {
        return generator_;
    };
    
private:
    inline float revolutionsToSteps(float revolutions) const {
        return (revolutions * stepsPerRevolutionGeared_);
    };

    inline float stepsToRevolutions(float steps) const {
        return (steps / static_cast<float>(stepsPerRevolutionGeared_));
    };

    Generic::Generator& generator_;
    State state_ = State::Undefined;
    uint32_t stepsPerRevolution_;
    float gearRatio_;
    int32_t stepsPerRevolutionGeared_;
};

} // namespace Generic
} // namespace Stepper

#endif // STEPPER_MOTOR_HPP