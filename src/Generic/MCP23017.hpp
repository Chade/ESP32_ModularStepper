#ifndef STEPPER_MCP23017_HPP
#define STEPPER_MCP23017_HPP

#include <cstddef>
#include <cstdint>
#include <mutex>

#include "PortExpander.hpp"

namespace Stepper {
namespace Generic {

/// Generic register-level MCP23017 16-bit I2C port expander driver (transport-agnostic).
class MCP23017 : public PortExpander {
public:
    static constexpr uint8_t PIN_COUNT = 16;
    static constexpr uint8_t DEFAULT_ADDRESS = 0x20;
    static constexpr uint8_t MIN_ADDRESS = 0x20;
    static constexpr uint8_t MAX_ADDRESS = 0x27;

    // Logical pin indices (Port A: 0..7, Port B: 8..15)
    static constexpr uint8_t GPA0 = 0;
    static constexpr uint8_t GPA1 = 1;
    static constexpr uint8_t GPA2 = 2;
    static constexpr uint8_t GPA3 = 3;
    static constexpr uint8_t GPA4 = 4;
    static constexpr uint8_t GPA5 = 5;
    static constexpr uint8_t GPA6 = 6;
    static constexpr uint8_t GPA7 = 7;
    static constexpr uint8_t GPB0 = 8;
    static constexpr uint8_t GPB1 = 9;
    static constexpr uint8_t GPB2 = 10;
    static constexpr uint8_t GPB3 = 11;
    static constexpr uint8_t GPB4 = 12;
    static constexpr uint8_t GPB5 = 13;
    static constexpr uint8_t GPB6 = 14;
    static constexpr uint8_t GPB7 = 15;

    // Register addresses (BANK = 0)
    static constexpr uint8_t REG_IODIRA = 0x00;
    static constexpr uint8_t REG_IODIRB = 0x01;
    static constexpr uint8_t REG_IPOLA = 0x02;
    static constexpr uint8_t REG_IPOLB = 0x03;
    static constexpr uint8_t REG_GPINTENA = 0x04;
    static constexpr uint8_t REG_GPINTENB = 0x05;
    static constexpr uint8_t REG_DEFVALA = 0x06;
    static constexpr uint8_t REG_DEFVALB = 0x07;
    static constexpr uint8_t REG_INTCONA = 0x08;
    static constexpr uint8_t REG_INTCONB = 0x09;
    static constexpr uint8_t REG_IOCONA = 0x0A;
    static constexpr uint8_t REG_IOCONB = 0x0B;
    static constexpr uint8_t REG_GPPUA = 0x0C;
    static constexpr uint8_t REG_GPPUB = 0x0D;
    static constexpr uint8_t REG_INTFA = 0x0E;
    static constexpr uint8_t REG_INTFB = 0x0F;
    static constexpr uint8_t REG_INTCAPA = 0x10;
    static constexpr uint8_t REG_INTCAPB = 0x11;
    static constexpr uint8_t REG_GPIOA = 0x12;
    static constexpr uint8_t REG_GPIOB = 0x13;
    static constexpr uint8_t REG_OLATA = 0x14;
    static constexpr uint8_t REG_OLATB = 0x15;

    // IOCON bit masks
    static constexpr uint8_t IOCON_INTPOL = 0x02;
    static constexpr uint8_t IOCON_ODR = 0x04;
    static constexpr uint8_t IOCON_SEQOP = 0x20;
    static constexpr uint8_t IOCON_MIRROR = 0x40;
    static constexpr uint8_t IOCON_BANK = 0x80;

    explicit MCP23017(uint8_t address = DEFAULT_ADDRESS,
                      bool mirrorInterrupts = true,
                      bool intOpenDrain = true,
                      bool intActiveHigh = false);

    ~MCP23017() override = default;

    bool init() override;
    bool isInitialized() const override { return initialized_; }
    uint8_t getPinCount() const override { return PIN_COUNT; }

    bool setPinIoMode(uint8_t pin, Pin::IoMode mode) override;
    bool setPinPullMode(uint8_t pin, Pin::PullMode pullMode) override;
    bool setPinLevel(uint8_t pin, bool level) override;
    bool getPinLevel(uint8_t pin) const override;

    bool writePort(uint16_t mask, uint16_t values) override;
    bool readPort(uint16_t& outValues) const override;

    bool attachPinInterrupt(uint8_t pin,
                            Pin::InterruptMode mode,
                            Pin::InterruptCallback callback,
                            void* user_ctx = nullptr) override;
    bool detachPinInterrupt(uint8_t pin) override;
    bool enablePinInterrupt(uint8_t pin) override;
    bool disablePinInterrupt(uint8_t pin) override;

    /// Reads INTF/INTCAP/GPIO registers in task context and dispatches matching pin callbacks.
    bool handleInterrupt();

    uint8_t getAddress() const { return address_; }

protected:
    // Implemented by concrete bus backends (e.g. ESP32::MCP23017 using ESP-IDF i2c_master).
    virtual bool writeRegisters(uint8_t startReg, const uint8_t* data, size_t len) = 0;
    virtual bool readRegisters(uint8_t startReg, uint8_t* data, size_t len) const = 0;

    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegister(uint8_t reg, uint8_t& outValue) const;
    bool writeRegisterPair(uint8_t regA, uint16_t value);

    struct InterruptSlot {
        Pin::InterruptMode mode {Pin::InterruptMode::Disable};
        Pin::InterruptCallback callback {nullptr};
        void* userCtx {nullptr};
        bool attached {false};
        bool enabled {false};
    };

    uint8_t address_ {DEFAULT_ADDRESS};
    bool mirrorInterrupts_ {true};
    bool intOpenDrain_ {true};
    bool intActiveHigh_ {false};

    mutable std::mutex mutex_;
    bool initialized_ {false};

    uint16_t iodir_ {0xFFFF};
    uint16_t gppu_ {0x0000};
    uint16_t gpinten_ {0x0000};
    uint16_t olat_ {0x0000};
    uint16_t lastGpio_ {0x0000};

    InterruptSlot interruptSlots_[PIN_COUNT] {};
};

} // namespace Generic
} // namespace Stepper

#endif // STEPPER_MCP23017_HPP
