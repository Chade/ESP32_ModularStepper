#ifndef STEPPER_SWITCH_MOCK_HPP
#define STEPPER_SWITCH_MOCK_HPP

#include "Generic/Switch.hpp"
#include "StepperPin_Mock.hpp"

namespace Stepper {
namespace Mock {

class Switch : public virtual Generic::Switch {
public:
    Switch() = delete;
    explicit Switch(Generic::Pin& pin)
        : Generic::Switch(pin) {}

    void enableInterrupt() override { enabled_ = true; }
    void disableInterrupt() override { enabled_ = false; }
    bool isInterruptEnabled() const { return enabled_; }

    void simulateEdge(Edge edge) {
        if (!enabled_) {
            return;
        }
        triggerCallback(edge);
    }

    void simulatePress(bool pressed) {
        if (pressed) {
            pin_.enable();
            simulateEdge(getPressEdge());
        } else {
            pin_.disable();
            simulateEdge(getReleaseEdge());
        }
    }

    bool enabled_ {true};
};

} // namespace Mock
} // namespace Stepper

#endif // STEPPER_SWITCH_MOCK_HPP
