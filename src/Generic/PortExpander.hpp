#ifndef STEPPER_PORT_EXPANDER_HPP
#define STEPPER_PORT_EXPANDER_HPP

#include <cassert>
#include <cstdint>
#include <memory>

#include "Pin.hpp"

namespace Stepper {
namespace Generic {

class PortExpanderPin;

/// Generic abstraction for digital I/O port expanders (e.g. MCP23017, PCF8575).
class PortExpander {
public:
    virtual ~PortExpander() = default;

    virtual bool init() = 0;
    virtual bool isInitialized() const = 0;
    virtual uint8_t getPinCount() const = 0;

    virtual bool setPinIoMode(uint8_t pin, Pin::IoMode mode) = 0;
    virtual bool setPinPullMode(uint8_t pin, Pin::PullMode pullMode) = 0;
    virtual bool setPinLevel(uint8_t pin, bool level) = 0;
    virtual bool getPinLevel(uint8_t pin) const = 0;

    virtual bool writePort(uint16_t mask, uint16_t values) = 0;
    virtual bool readPort(uint16_t& outValues) const = 0;

    virtual bool supportsPinInterrupt() const { return false; }

    virtual bool attachPinInterrupt(uint8_t pin,
                                    Pin::InterruptMode mode,
                                    Pin::InterruptCallback callback,
                                    void* user_ctx = nullptr) {
        (void)pin;
        (void)mode;
        (void)callback;
        (void)user_ctx;
        return false;
    }

    virtual bool detachPinInterrupt(uint8_t pin) {
        (void)pin;
        return false;
    }

    virtual bool enablePinInterrupt(uint8_t pin) {
        (void)pin;
        return false;
    }

    virtual bool disablePinInterrupt(uint8_t pin) {
        (void)pin;
        return false;
    }

    inline std::unique_ptr<PortExpanderPin> createPin(int8_t pin,
                                                      Pin::IoMode ioMode = Pin::IoMode::Input_Output,
                                                      Pin::PullMode pullMode = Pin::PullMode::Floating);

    inline std::unique_ptr<PortExpanderPin> createPin(uint8_t pin,
                                                      bool inverse,
                                                      Pin::IoMode ioMode = Pin::IoMode::Input_Output,
                                                      Pin::PullMode pullMode = Pin::PullMode::Floating);
};

/// Generic::Pin implementation backed by a PortExpander channel.
class PortExpanderPin : public Pin {
public:
    PortExpanderPin() = delete;

    PortExpanderPin(PortExpander& expander,
                    int8_t pin,
                    IoMode ioMode = IoMode::Input_Output,
                    PullMode pullMode = PullMode::Floating)
            : Pin(pin, ioMode, pullMode),
              expander_(expander) {
        assert(gpio_ < expander_.getPinCount());
        if (expander_.isInitialized()) {
            applyConfig();
        }
    }

    PortExpanderPin(PortExpander& expander,
                    uint8_t pin,
                    bool inverse,
                    IoMode ioMode = IoMode::Input_Output,
                    PullMode pullMode = PullMode::Floating)
            : Pin(pin, inverse, ioMode, pullMode),
              expander_(expander) {
        assert(gpio_ < expander_.getPinCount());
        if (expander_.isInitialized()) {
            applyConfig();
        }
    }

    ~PortExpanderPin() override {
        if (intrAttached_) {
            detachInterrupt();
        }
    }

    /// Re-applies cached ioMode_ and pullMode_ (useful when constructed before expander.init()).
    void applyConfig() {
        setIoMode(ioMode_);
        setPullMode(pullMode_);
    }

    void setIoMode(IoMode mode) override {
        ioMode_ = mode;
        expander_.setPinIoMode(gpio_, mode);
    }

    void setPullMode(PullMode pullMode) override {
        if (!expander_.setPinPullMode(gpio_, pullMode) && pullMode == PullMode::PullDown) {
            pullMode_ = PullMode::Floating;
        } else {
            pullMode_ = pullMode;
        }
    }

    bool isEnabled() const override {
        return expander_.getPinLevel(gpio_) == enableLevel_;
    }

    bool isDisabled() const override {
        return expander_.getPinLevel(gpio_) != enableLevel_;
    }

    void enable() override {
        expander_.setPinLevel(gpio_, enableLevel_);
    }

    void disable() override {
        expander_.setPinLevel(gpio_, !enableLevel_);
    }

    void setLevel(bool level) override {
        expander_.setPinLevel(gpio_, level);
    }

    bool getLevel() const override {
        return expander_.getPinLevel(gpio_);
    }

    bool isNative() const override { return false; }

    bool supportsInterrupt() const override {
        return expander_.supportsPinInterrupt();
    }

    bool attachInterrupt(InterruptMode mode, InterruptCallback callback, void* user_ctx = nullptr) override {
        const bool ok = expander_.attachPinInterrupt(gpio_, mode, callback, user_ctx);
        intrAttached_ = ok;
        return ok;
    }

    bool detachInterrupt() override {
        intrAttached_ = false;
        return expander_.detachPinInterrupt(gpio_);
    }

    bool enableInterrupt() override {
        if (!intrAttached_) {
            return false;
        }
        return expander_.enablePinInterrupt(gpio_);
    }

    bool disableInterrupt() override {
        if (!intrAttached_) {
            return false;
        }
        return expander_.disablePinInterrupt(gpio_);
    }

    PortExpander& getExpander() { return expander_; }
    const PortExpander& getExpander() const { return expander_; }

protected:
    PortExpander& expander_;
    bool intrAttached_ {false};
};

inline std::unique_ptr<PortExpanderPin> PortExpander::createPin(int8_t pin,
                                                                Pin::IoMode ioMode,
                                                                Pin::PullMode pullMode) {
    return std::make_unique<PortExpanderPin>(*this, pin, ioMode, pullMode);
}

inline std::unique_ptr<PortExpanderPin> PortExpander::createPin(uint8_t pin,
                                                                bool inverse,
                                                                Pin::IoMode ioMode,
                                                                Pin::PullMode pullMode) {
    return std::make_unique<PortExpanderPin>(*this, pin, inverse, ioMode, pullMode);
}

} // namespace Generic
} // namespace Stepper

#endif // STEPPER_PORT_EXPANDER_HPP
