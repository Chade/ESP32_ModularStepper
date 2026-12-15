#ifndef STEPPER_QUADRATURE_ENCODER_HPP
#define STEPPER_QUADRATURE_ENCODER_HPP

#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>

#if defined(ESP_PLATFORM) || defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <esp_attr.h>
#define STEPPER_QUADRATURE_IRAM IRAM_ATTR
#else
#define STEPPER_QUADRATURE_IRAM
#endif

#include "Pin.hpp"
#include "Switch.hpp"

namespace Stepper {
namespace Generic {

/// 4-step Gray-code quadrature decoder returning signed detent clicks.
class QuadratureDecoder {
public:
    explicit QuadratureDecoder(uint8_t stepsPerDetent = 4)
            : stepsPerDetent_(stepsPerDetent == 0 ? 1 : stepsPerDetent) {}

    void setStepsPerDetent(uint8_t stepsPerDetent) {
        stepsPerDetent_ = (stepsPerDetent == 0) ? 1 : stepsPerDetent;
        accum_ = 0;
    }

    uint8_t getStepsPerDetent() const {
        return stepsPerDetent_;
    }

    void STEPPER_QUADRATURE_IRAM reset(uint8_t initialAbState = 0) {
        prevState_ = static_cast<uint8_t>(initialAbState & 0x03U);
        accum_ = 0;
    }

    /// Processes a new 2-bit (A<<1 | B) sample; returns signed detent clicks.
    int32_t STEPPER_QUADRATURE_IRAM update(uint8_t abState) {
        const uint8_t curr = static_cast<uint8_t>(abState & 0x03U);
        const uint8_t gPrev = static_cast<uint8_t>(prevState_ ^ (prevState_ >> 1U));
        const uint8_t gCurr = static_cast<uint8_t>(curr ^ (curr >> 1U));
        prevState_ = curr;

        const uint8_t diff = static_cast<uint8_t>((gPrev - gCurr) & 0x03U);
        if (diff == 1U) {
            ++accum_;
        } else if (diff == 3U) {
            --accum_;
        } else {
            return 0;
        }

        const int32_t step = static_cast<int32_t>(stepsPerDetent_);
        if (accum_ >= step) {
            accum_ -= step;
            return 1;
        }
        if (accum_ <= -step) {
            accum_ += step;
            return -1;
        }
        return 0;
    }

private:
    uint8_t stepsPerDetent_ {4};
    uint8_t prevState_ {0};
    int32_t accum_ {0};
};

/// Generic quadrature encoder abstraction built on two input Pins and an optional Switch button.
class QuadratureEncoder {
public:
    using TurnCallback = std::function<void(int32_t delta, int32_t position, void* user_ctx)>;
    using SimpleTurnCallback = std::function<void(int32_t delta, int32_t position)>;
    using DeltaCallback = std::function<void(int32_t delta)>;

    QuadratureEncoder() = delete;

    QuadratureEncoder(Pin& pinA, Pin& pinB, Switch* button = nullptr, uint8_t stepsPerDetent = 4)
            : pinA_(pinA),
              pinB_(pinB),
              button_(button),
              decoder_(stepsPerDetent) {
        assert(pinA_.getIoMode() == Pin::IoMode::Input || pinA_.getIoMode() == Pin::IoMode::Input_Output);
        assert(pinB_.getIoMode() == Pin::IoMode::Input || pinB_.getIoMode() == Pin::IoMode::Input_Output);
        decoder_.reset(readAbState());
    }

    QuadratureEncoder(Pin& pinA, Pin& pinB, Switch& button, uint8_t stepsPerDetent = 4)
            : QuadratureEncoder(pinA, pinB, &button, stepsPerDetent) {}

    virtual ~QuadratureEncoder() = default;

    virtual bool init() = 0;
    virtual void enableInterrupt() = 0;
    virtual void disableInterrupt() = 0;

    virtual void setStepsPerDetent(uint8_t stepsPerDetent) {
        decoder_.setStepsPerDetent(stepsPerDetent);
    }

    uint8_t getStepsPerDetent() const {
        return decoder_.getStepsPerDetent();
    }

    void setInverted(bool inverted) {
        inverted_.store(inverted, std::memory_order_release);
    }

    bool isInverted() const {
        return inverted_.load(std::memory_order_acquire);
    }

    int32_t getPosition() const {
        return position_.load(std::memory_order_acquire);
    }

    void setPosition(int32_t position) {
        position_.store(position, std::memory_order_release);
    }

    int32_t consumeDelta() {
        return delta_.exchange(0, std::memory_order_acq_rel);
    }

    int32_t peekDelta() const {
        return delta_.load(std::memory_order_acquire);
    }

    virtual void reset(int32_t position = 0) {
        position_.store(position, std::memory_order_release);
        delta_.store(0, std::memory_order_release);
        decoder_.reset(readAbState());
    }

    uint8_t readAbState() const {
        const uint8_t a = pinA_.getLevel() ? 1U : 0U;
        const uint8_t b = pinB_.getLevel() ? 1U : 0U;
        return static_cast<uint8_t>((a << 1U) | b);
    }

    /// Processes a 2-bit (A<<1 | B) quadrature sample, updating position/delta and firing callbacks.
    int32_t processSample(uint8_t abState) {
        int32_t clicks = decoder_.update(abState);
        if (clicks == 0) {
            return 0;
        }
        if (inverted_.load(std::memory_order_acquire)) {
            clicks = -clicks;
        }
        const int32_t newPos = position_.fetch_add(clicks, std::memory_order_acq_rel) + clicks;
        delta_.fetch_add(clicks, std::memory_order_acq_rel);
        triggerCallback(clicks, newPos);
        return clicks;
    }

    int32_t sample() {
        return processSample(readAbState());
    }

    Pin& getPinA() { return pinA_; }
    const Pin& getPinA() const { return pinA_; }

    Pin& getPinB() { return pinB_; }
    const Pin& getPinB() const { return pinB_; }

    bool hasButton() const { return button_ != nullptr; }
    Switch* getButton() { return button_; }
    const Switch* getButton() const { return button_; }

    bool isButtonPressed() const {
        return button_ != nullptr && button_->isPressed();
    }

    bool isButtonReleased() const {
        return button_ == nullptr || button_->isReleased();
    }

    void registerButtonCallback(Switch::Edge edge, Switch::SwitchCallback callback, void* user_ctx = nullptr) {
        if (button_ != nullptr) {
            button_->registerCallback(edge, callback, user_ctx);
        }
    }

    void registerButtonCallback(Switch::SwitchCallback callback, void* user_ctx = nullptr) {
        if (button_ != nullptr) {
            button_->registerCallback(callback, user_ctx);
        }
    }

    void registerButtonCallback(Switch::Edge edge, Switch::SimpleCallback callback) {
        if (button_ != nullptr) {
            button_->registerCallback(edge, callback);
        }
    }

    void registerButtonCallback(Switch::SimpleCallback callback) {
        if (button_ != nullptr) {
            button_->registerCallback(callback);
        }
    }

    void registerButtonCallback(Switch::Edge edge, Switch::VoidCallback callback) {
        if (button_ != nullptr) {
            button_->registerCallback(edge, callback);
        }
    }

    void registerButtonCallback(Switch::VoidCallback callback) {
        if (button_ != nullptr) {
            button_->registerCallback(callback);
        }
    }

    void registerButtonCallbackOnPress(Switch::SwitchCallback callback, void* user_ctx = nullptr) {
        if (button_ != nullptr) {
            button_->registerCallbackOnPress(callback, user_ctx);
        }
    }

    void registerButtonCallbackOnPress(Switch::SimpleCallback callback) {
        if (button_ != nullptr) {
            button_->registerCallbackOnPress(callback);
        }
    }

    void registerButtonCallbackOnPress(Switch::VoidCallback callback) {
        if (button_ != nullptr) {
            button_->registerCallbackOnPress(callback);
        }
    }

    void registerButtonCallbackOnRelease(Switch::SwitchCallback callback, void* user_ctx = nullptr) {
        if (button_ != nullptr) {
            button_->registerCallbackOnRelease(callback, user_ctx);
        }
    }

    void registerButtonCallbackOnRelease(Switch::SimpleCallback callback) {
        if (button_ != nullptr) {
            button_->registerCallbackOnRelease(callback);
        }
    }

    void registerButtonCallbackOnRelease(Switch::VoidCallback callback) {
        if (button_ != nullptr) {
            button_->registerCallbackOnRelease(callback);
        }
    }

    void unregisterButtonCallback(Switch::Edge edge = Switch::Edge::Both) {
        if (button_ != nullptr) {
            button_->unregisterCallback(edge);
        }
    }

    void registerCallback(TurnCallback callback, void* user_ctx = nullptr) {
        {
            std::lock_guard<std::mutex> lock(callbackMutex_);
            turnCallback_ = callback;
            turnCallbackUserCtx_ = user_ctx;
        }
        if (callback) {
            onCallbackRegistered();
        }
    }

    void registerCallback(SimpleTurnCallback callback) {
        if (!callback) {
            unregisterCallback();
            return;
        }
        registerCallback([callback](int32_t delta, int32_t position, void*) {
            callback(delta, position);
        }, nullptr);
    }

    void registerCallback(DeltaCallback callback) {
        if (!callback) {
            unregisterCallback();
            return;
        }
        registerCallback([callback](int32_t delta, int32_t, void*) {
            callback(delta);
        }, nullptr);
    }

    void registerCallback(std::nullptr_t) {
        unregisterCallback();
    }

    void unregisterCallback() {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        turnCallback_ = nullptr;
        turnCallbackUserCtx_ = nullptr;
    }

    bool hasCallback() const {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        return turnCallback_ != nullptr;
    }

    void triggerCallback(int32_t delta, int32_t position) {
        TurnCallback cb;
        void* ctx = nullptr;
        {
            std::lock_guard<std::mutex> lock(callbackMutex_);
            cb = turnCallback_;
            ctx = turnCallbackUserCtx_;
        }
        if (cb) {
            cb(delta, position, ctx);
        }
    }

protected:
    virtual void onCallbackRegistered() {
        enableInterrupt();
    }

    Pin& pinA_;
    Pin& pinB_;
    Switch* button_ {nullptr};
    QuadratureDecoder decoder_;
    std::atomic<bool> inverted_ {false};
    std::atomic<int32_t> position_ {0};
    std::atomic<int32_t> delta_ {0};

    mutable std::mutex callbackMutex_;
    TurnCallback turnCallback_ {nullptr};
    void* turnCallbackUserCtx_ {nullptr};
};

} // namespace Generic
} // namespace Stepper

#endif // STEPPER_QUADRATURE_ENCODER_HPP
