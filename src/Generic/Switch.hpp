#ifndef STEPPER_SWITCH_HPP
#define STEPPER_SWITCH_HPP

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <functional>

#include "Helper.hpp"
#include "Pin.hpp"

namespace Stepper {
namespace Generic {

class Switch {
public:
    enum class Edge : uint8_t {
        None = 0,
        Rising = 1,
        Falling = 2,
        Both = 3,
        Any = Both
    };

    using SwitchCallback = std::function<void(Edge edge, void* user_ctx)>;
    using SimpleCallback = std::function<void(Edge edge)>;
    using VoidCallback = std::function<void()>;

    Switch() = delete;
    explicit Switch(Pin& pin)
            : pin_(pin) {
        assert(pin_.getIoMode() == Pin::IoMode::Input || pin_.getIoMode() == Pin::IoMode::Input_Output);
    }

    virtual ~Switch() = default;

    virtual void enableInterrupt() = 0;
    virtual void disableInterrupt() = 0;

    bool isPressed() const {
        return pin_.isEnabled();
    }

    bool isReleased() const {
        return pin_.isDisabled();
    }

    bool getLevel() const {
        return pin_.getLevel();
    }

    Edge getPressEdge() const {
        return pin_.getLevelEnabled() ? Edge::Rising : Edge::Falling;
    }

    Edge getReleaseEdge() const {
        return pin_.getLevelEnabled() ? Edge::Falling : Edge::Rising;
    }

    Pin& getPin() {
        return pin_;
    }

    const Pin& getPin() const {
        return pin_;
    }

    void setPullMode(Pin::PullMode pullMode) {
        pin_.setPullMode(pullMode);
    }

    Pin::PullMode getPullMode() const {
        return pin_.getPullMode();
    }

    void setDebounceUs(uint32_t debounce_us) {
        debounce_us_ = debounce_us;
    }

    uint32_t getDebounceUs() const {
        return debounce_us_;
    }

    // Register callback with Edge, callback, and user context
    void registerCallback(Edge edge, SwitchCallback callback, void* user_ctx = nullptr) {
        if (compare_enums(edge, Edge::Rising)) {
            callbackRising_ = callback;
            callbackRisingUserCtx_ = user_ctx;
        }
        if (compare_enums(edge, Edge::Falling)) {
            callbackFalling_ = callback;
            callbackFallingUserCtx_ = user_ctx;
        }
        enableInterrupt();
    }

    // Register callback for both rising and falling edges
    void registerCallback(SwitchCallback callback, void* user_ctx = nullptr) {
        registerCallback(Edge::Both, callback, user_ctx);
    }

    // Register callback on rising edge only
    void registerCallbackOnRising(SwitchCallback callback, void* user_ctx = nullptr) {
        registerCallback(Edge::Rising, callback, user_ctx);
    }

    // Register callback on falling edge only
    void registerCallbackOnFalling(SwitchCallback callback, void* user_ctx = nullptr) {
        registerCallback(Edge::Falling, callback, user_ctx);
    }

    // Register callback on logical press / release edge
    void registerCallbackOnPress(SwitchCallback callback, void* user_ctx = nullptr) {
        registerCallback(getPressEdge(), callback, user_ctx);
    }

    void registerCallbackOnRelease(SwitchCallback callback, void* user_ctx = nullptr) {
        registerCallback(getReleaseEdge(), callback, user_ctx);
    }

    // Overloads for SimpleCallback (void(Edge))
    void registerCallback(Edge edge, SimpleCallback callback) {
        registerCallback(edge, [callback](Edge e, void*) {
            if (callback) callback(e);
        }, nullptr);
    }

    void registerCallback(SimpleCallback callback) {
        registerCallback(Edge::Both, callback);
    }

    void registerCallbackOnRising(SimpleCallback callback) {
        registerCallback(Edge::Rising, callback);
    }

    void registerCallbackOnFalling(SimpleCallback callback) {
        registerCallback(Edge::Falling, callback);
    }

    void registerCallbackOnPress(SimpleCallback callback) {
        registerCallback(getPressEdge(), callback);
    }

    void registerCallbackOnRelease(SimpleCallback callback) {
        registerCallback(getReleaseEdge(), callback);
    }

    // Overloads for VoidCallback (void())
    void registerCallback(Edge edge, VoidCallback callback) {
        registerCallback(edge, [callback](Edge, void*) {
            if (callback) callback();
        }, nullptr);
    }

    void registerCallback(VoidCallback callback) {
        registerCallback(Edge::Both, callback);
    }

    void registerCallbackOnRising(VoidCallback callback) {
        registerCallback(Edge::Rising, callback);
    }

    void registerCallbackOnFalling(VoidCallback callback) {
        registerCallback(Edge::Falling, callback);
    }

    void registerCallbackOnPress(VoidCallback callback) {
        registerCallback(getPressEdge(), callback);
    }

    void registerCallbackOnRelease(VoidCallback callback) {
        registerCallback(getReleaseEdge(), callback);
    }

    // Overload for nullptr to unregister cleanly
    void registerCallback(std::nullptr_t) {
        unregisterCallback(Edge::Both);
    }

    // Unregister callback
    void unregisterCallback(Edge edge = Edge::Both) {
        if (compare_enums(edge, Edge::Rising)) {
            callbackRising_ = nullptr;
            callbackRisingUserCtx_ = nullptr;
        }
        if (compare_enums(edge, Edge::Falling)) {
            callbackFalling_ = nullptr;
            callbackFallingUserCtx_ = nullptr;
        }
        if (callbackRising_ == nullptr && callbackFalling_ == nullptr) {
            disableInterrupt();
        }
    }

    bool hasCallback(Edge edge = Edge::Both) const {
        if (edge == Edge::Rising) {
            return callbackRising_ != nullptr;
        }
        if (edge == Edge::Falling) {
            return callbackFalling_ != nullptr;
        }
        if (edge == Edge::Both) {
            return callbackRising_ != nullptr && callbackFalling_ != nullptr;
        }
        return false;
    }

    // Trigger registered callbacks for a specific edge
    void triggerCallback(Edge edge) {
        if (callbackRising_ && compare_enums(edge, Edge::Rising)) {
            callbackRising_(Edge::Rising, callbackRisingUserCtx_);
        }
        if (callbackFalling_ && compare_enums(edge, Edge::Falling)) {
            callbackFalling_(Edge::Falling, callbackFallingUserCtx_);
        }
    }

protected:
    Pin& pin_;
    uint32_t debounce_us_ {0};

    void* callbackRisingUserCtx_ {nullptr};
    SwitchCallback callbackRising_ {nullptr};

    void* callbackFallingUserCtx_ {nullptr};
    SwitchCallback callbackFalling_ {nullptr};
};

} // namespace Generic
} // namespace Stepper

#endif // STEPPER_SWITCH_HPP
