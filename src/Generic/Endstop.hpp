#ifndef STEPPER_ENDSTOP_HPP
#define STEPPER_ENDSTOP_HPP

#include "Switch.hpp"

namespace Stepper {
namespace Generic {

class Endstop : public virtual Switch {
public:
    using EndstopCallback = SwitchCallback;

    Endstop() = delete;
    explicit Endstop(Pin& pin)
            : Switch(pin) {}

    ~Endstop() override = default;

    bool isTriggered() const {
        return isPressed();
    }

    Edge getTriggerEdge() const {
        return getPressEdge();
    }

    void registerCallbackOnTrigger(EndstopCallback callback, void* user_ctx = nullptr) {
        registerCallbackOnPress(callback, user_ctx);
    }

    void registerCallbackOnTrigger(SimpleCallback callback) {
        registerCallbackOnPress(callback);
    }

    void registerCallbackOnTrigger(VoidCallback callback) {
        registerCallbackOnPress(callback);
    }
};

} // namespace Generic
} // namespace Stepper

#endif // STEPPER_ENDSTOP_HPP
