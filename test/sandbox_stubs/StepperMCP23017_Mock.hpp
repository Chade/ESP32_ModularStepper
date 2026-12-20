#ifndef STEPPER_MCP23017_MOCK_HPP
#define STEPPER_MCP23017_MOCK_HPP

#include <cstddef>
#include <cstdint>

#include "Generic/MCP23017.hpp"

namespace Stepper {
namespace Mock {

class MCP23017 : public Generic::MCP23017 {
public:
    explicit MCP23017(uint8_t address = DEFAULT_ADDRESS,
                      bool mirrorInterrupts = true,
                      bool intOpenDrain = true,
                      bool intActiveHigh = false)
            : Generic::MCP23017(address, mirrorInterrupts, intOpenDrain, intActiveHigh) {}

    bool supportsPinInterrupt() const override { return true; }

    uint8_t getReg(uint8_t reg) const {
        return (reg < sizeof(regs_)) ? regs_[reg] : 0;
    }

    bool isInterruptPending() const {
        return regs_[REG_INTFA] != 0 || regs_[REG_INTFB] != 0;
    }

    /// Simulates an external voltage transition on a pin (effective when configured as input).
    void simulateExternalPinLevel(uint8_t pin, bool level) {
        if (pin >= PIN_COUNT) {
            return;
        }
        const uint16_t bit = static_cast<uint16_t>(1U << pin);
        const bool portB = (pin >= 8);
        const uint8_t regShift = portB ? 8 : 0;
        const uint8_t localBit = static_cast<uint8_t>(1U << (pin & 0x07U));

        const uint8_t iodirReg = portB ? REG_IODIRB : REG_IODIRA;
        const uint8_t gpintenReg = portB ? REG_GPINTENB : REG_GPINTENA;
        const uint8_t intfReg = portB ? REG_INTFB : REG_INTFA;
        const uint8_t intcapReg = portB ? REG_INTCAPB : REG_INTCAPA;
        const uint8_t gpioReg = portB ? REG_GPIOB : REG_GPIOA;

        const bool wasLevel = (regs_[gpioReg] & localBit) != 0;
        if (level) {
            externalInputs_ |= bit;
        } else {
            externalInputs_ &= static_cast<uint16_t>(~bit);
        }

        // Refresh GPIO only if pin is configured as input
        if ((regs_[iodirReg] & localBit) != 0) {
            if (level) {
                regs_[gpioReg] |= localBit;
            } else {
                regs_[gpioReg] &= static_cast<uint8_t>(~localBit);
            }

            if (level != wasLevel && (regs_[gpintenReg] & localBit) != 0) {
                // Real MCP23017 latches INTCAP on the first interrupt event until cleared by reading INTCAP/GPIO.
                if (regs_[intfReg] == 0) {
                    regs_[intcapReg] = regs_[gpioReg];
                }
                regs_[intfReg] |= localBit;
            }
        }
        (void)regShift;
    }

protected:
    void refreshGpio(bool portB) {
        const uint8_t iodirReg = portB ? REG_IODIRB : REG_IODIRA;
        const uint8_t olatReg = portB ? REG_OLATB : REG_OLATA;
        const uint8_t gpioReg = portB ? REG_GPIOB : REG_GPIOA;
        const uint8_t extByte = portB ? static_cast<uint8_t>((externalInputs_ >> 8U) & 0xFFU)
                                      : static_cast<uint8_t>(externalInputs_ & 0xFFU);
        const uint8_t iodir = regs_[iodirReg];
        regs_[gpioReg] = static_cast<uint8_t>((iodir & extByte) | (~iodir & regs_[olatReg]));
    }

    bool writeRegisters(uint8_t startReg, const uint8_t* data, size_t len) override {
        if (startReg >= sizeof(regs_) || (data == nullptr && len > 0)) {
            return false;
        }
        bool touchA = false;
        bool touchB = false;
        for (size_t i = 0; i < len; ++i) {
            const uint8_t reg = static_cast<uint8_t>(startReg + i);
            if (reg >= sizeof(regs_)) {
                return false;
            }
            regs_[reg] = data[i];
            if (reg == REG_IODIRA || reg == REG_OLATA || reg == REG_GPPUA) {
                touchA = true;
            } else if (reg == REG_IODIRB || reg == REG_OLATB || reg == REG_GPPUB) {
                touchB = true;
            }
        }
        if (touchA) {
            refreshGpio(false);
        }
        if (touchB) {
            refreshGpio(true);
        }
        return true;
    }

    bool readRegisters(uint8_t startReg, uint8_t* data, size_t len) const override {
        if (startReg >= sizeof(regs_) || data == nullptr) {
            return false;
        }
        bool clearIntA = false;
        bool clearIntB = false;
        for (size_t i = 0; i < len; ++i) {
            const uint8_t reg = static_cast<uint8_t>(startReg + i);
            if (reg >= sizeof(regs_)) {
                return false;
            }
            data[i] = regs_[reg];
            if (reg == REG_INTCAPA || reg == REG_GPIOA) {
                clearIntA = true;
            } else if (reg == REG_INTCAPB || reg == REG_GPIOB) {
                clearIntB = true;
            }
        }
        if (clearIntA) {
            regs_[REG_INTFA] = 0;
        }
        if (clearIntB) {
            regs_[REG_INTFB] = 0;
        }
        return true;
    }

private:
    mutable uint8_t regs_[22] {};
    uint16_t externalInputs_ {0};
};

} // namespace Mock
} // namespace Stepper

#endif // STEPPER_MCP23017_MOCK_HPP
