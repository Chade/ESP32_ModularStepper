#ifndef STEPPER_ENDSTOP_MOCK_HPP
#define STEPPER_ENDSTOP_MOCK_HPP

#include "Generic/Endstop.hpp"
#include "StepperSwitch_Mock.hpp"

namespace Stepper {
namespace Mock {

class Endstop : public Mock::Switch, public Generic::Endstop {
public:
    Endstop() = delete;
    explicit Endstop(Generic::Pin& pin)
        : Generic::Switch(pin), Mock::Switch(pin), Generic::Endstop(pin) {}

    void simulateTrigger(bool triggered) {
        simulatePress(triggered);
    }
};

} // namespace Mock
} // namespace Stepper

#endif // STEPPER_ENDSTOP_MOCK_HPP
