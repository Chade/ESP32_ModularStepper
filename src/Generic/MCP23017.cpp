#include "MCP23017.hpp"
#include "Log.hpp"

namespace Stepper {
namespace Generic {

MCP23017::MCP23017(uint8_t address,
                   bool mirrorInterrupts,
                   bool intOpenDrain,
                   bool intActiveHigh)
        : address_(address),
          mirrorInterrupts_(mirrorInterrupts),
          intOpenDrain_(intOpenDrain),
          intActiveHigh_(intActiveHigh) {
}

bool MCP23017::writeRegister(uint8_t reg, uint8_t value) {
    return writeRegisters(reg, &value, 1);
}

bool MCP23017::readRegister(uint8_t reg, uint8_t& outValue) const {
    return readRegisters(reg, &outValue, 1);
}

bool MCP23017::writeRegisterPair(uint8_t regA, uint16_t value) {
    const uint8_t buf[2] = {
        static_cast<uint8_t>(value & 0xFFU),
        static_cast<uint8_t>((value >> 8U) & 0xFFU)
    };
    return writeRegisters(regA, buf, sizeof(buf));
}

bool MCP23017::init() {
    if (address_ < MIN_ADDRESS || address_ > MAX_ADDRESS) {
        LOG_ERROR("MCP23017: invalid I2C address 0x%02X (expected 0x%02X..0x%02X)",
                  address_, MIN_ADDRESS, MAX_ADDRESS);
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    // Ensure BANK=0 in case the chip was previously left in BANK=1 mode (0x05 is IOCON in BANK=1, GPINTENB in BANK=0).
    if (!writeRegister(0x05, 0x00)) {
        LOG_ERROR("MCP23017 (0x%02X): failed to reset BANK mode", address_);
        return false;
    }

    uint8_t iocon = 0;
    if (mirrorInterrupts_) {
        iocon |= IOCON_MIRROR;
    }
    if (intOpenDrain_) {
        iocon |= IOCON_ODR;
    }
    if (intActiveHigh_) {
        iocon |= IOCON_INTPOL;
    }
    if (!writeRegister(REG_IOCONA, iocon)) {
        LOG_ERROR("MCP23017 (0x%02X): failed to write IOCON", address_);
        return false;
    }

    const uint16_t nextIodir = 0xFFFF;
    const uint16_t nextGppu = 0x0000;
    const uint16_t nextGpinten = 0x0000;
    const uint16_t nextOlat = 0x0000;

    if (!writeRegisterPair(REG_IODIRA, nextIodir) ||
        !writeRegisterPair(REG_IPOLA, 0x0000) ||
        !writeRegisterPair(REG_GPINTENA, nextGpinten) ||
        !writeRegisterPair(REG_DEFVALA, 0x0000) ||
        !writeRegisterPair(REG_INTCONA, 0x0000) ||
        !writeRegisterPair(REG_GPPUA, nextGppu) ||
        !writeRegisterPair(REG_OLATA, nextOlat)) {
        LOG_ERROR("MCP23017 (0x%02X): failed to initialize registers", address_);
        return false;
    }

    // Read GPIOA/GPIOB to clear any latched interrupts and seed lastGpio_.
    uint8_t gpioBuf[2] = {0, 0};
    if (!readRegisters(REG_GPIOA, gpioBuf, sizeof(gpioBuf))) {
        LOG_ERROR("MCP23017 (0x%02X): failed to read initial GPIO state", address_);
        return false;
    }

    iodir_ = nextIodir;
    gppu_ = nextGppu;
    gpinten_ = nextGpinten;
    olat_ = nextOlat;
    lastGpio_ = static_cast<uint16_t>(gpioBuf[0] | (static_cast<uint16_t>(gpioBuf[1]) << 8U));
    initialized_ = true;
    return true;
}

bool MCP23017::setPinIoMode(uint8_t pin, Pin::IoMode mode) {
    if (pin >= PIN_COUNT) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    const uint16_t bit = static_cast<uint16_t>(1U << pin);
    const bool portB = (pin >= 8);
    const uint8_t shift = portB ? 8 : 0;

    uint16_t nextIodir = iodir_;
    uint16_t nextGppu = gppu_;
    uint16_t nextGpinten = gpinten_;

    switch (mode) {
        case Pin::IoMode::Input:
            nextIodir |= bit;
            break;
        case Pin::IoMode::Disable:
            nextIodir |= bit;
            nextGppu &= static_cast<uint16_t>(~bit);
            nextGpinten &= static_cast<uint16_t>(~bit);
            break;
        case Pin::IoMode::Output:
        case Pin::IoMode::Input_Output:
            nextIodir &= static_cast<uint16_t>(~bit);
            nextGpinten &= static_cast<uint16_t>(~bit);
            break;
        default:
            return false;
    }

    if (nextGpinten != gpinten_) {
        const uint8_t reg = portB ? REG_GPINTENB : REG_GPINTENA;
        if (!writeRegister(reg, static_cast<uint8_t>((nextGpinten >> shift) & 0xFFU))) {
            return false;
        }
        gpinten_ = nextGpinten;
    }

    if (nextGppu != gppu_) {
        const uint8_t reg = portB ? REG_GPPUB : REG_GPPUA;
        if (!writeRegister(reg, static_cast<uint8_t>((nextGppu >> shift) & 0xFFU))) {
            return false;
        }
        gppu_ = nextGppu;
    }

    const uint8_t iodirReg = portB ? REG_IODIRB : REG_IODIRA;
    if (!writeRegister(iodirReg, static_cast<uint8_t>((nextIodir >> shift) & 0xFFU))) {
        return false;
    }
    iodir_ = nextIodir;
    return true;
}

bool MCP23017::setPinPullMode(uint8_t pin, Pin::PullMode pullMode) {
    if (pin >= PIN_COUNT) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    const uint16_t bit = static_cast<uint16_t>(1U << pin);
    const bool portB = (pin >= 8);
    const uint8_t shift = portB ? 8 : 0;
    uint16_t nextGppu = gppu_;
    bool supported = true;

    switch (pullMode) {
        case Pin::PullMode::PullUp:
            nextGppu |= bit;
            break;
        case Pin::PullMode::Floating:
            nextGppu &= static_cast<uint16_t>(~bit);
            break;
        case Pin::PullMode::PullDown:
            LOG_WARN("MCP23017 (0x%02X): PullDown is not supported on pin %u; setting Floating", address_, pin);
            nextGppu &= static_cast<uint16_t>(~bit);
            supported = false;
            break;
        default:
            return false;
    }

    const uint8_t reg = portB ? REG_GPPUB : REG_GPPUA;
    if (!writeRegister(reg, static_cast<uint8_t>((nextGppu >> shift) & 0xFFU))) {
        return false;
    }
    gppu_ = nextGppu;
    return supported;
}

bool MCP23017::setPinLevel(uint8_t pin, bool level) {
    if (pin >= PIN_COUNT) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    const uint16_t bit = static_cast<uint16_t>(1U << pin);
    const uint16_t nextOlat = level ? static_cast<uint16_t>(olat_ | bit)
                                    : static_cast<uint16_t>(olat_ & ~bit);

    const bool portB = (pin >= 8);
    const uint8_t reg = portB ? REG_OLATB : REG_OLATA;
    const uint8_t shift = portB ? 8 : 0;
    if (!writeRegister(reg, static_cast<uint8_t>((nextOlat >> shift) & 0xFFU))) {
        return false;
    }
    olat_ = nextOlat;
    return true;
}

bool MCP23017::getPinLevel(uint8_t pin) const {
    if (pin >= PIN_COUNT) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    const bool portB = (pin >= 8);
    const uint8_t reg = portB ? REG_GPIOB : REG_GPIOA;
    const uint8_t bit = static_cast<uint8_t>(1U << (pin & 0x07U));

    uint8_t portVal = 0;
    if (!readRegister(reg, portVal)) {
        return false;
    }
    return (portVal & bit) != 0;
}

bool MCP23017::writePort(uint16_t mask, uint16_t values) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    const uint16_t nextOlat = static_cast<uint16_t>((olat_ & ~mask) | (values & mask));
    const bool touchA = (mask & 0x00FFU) != 0;
    const bool touchB = (mask & 0xFF00U) != 0;

    bool ok = true;
    if (touchA && touchB) {
        ok = writeRegisterPair(REG_OLATA, nextOlat);
    } else if (touchA) {
        ok = writeRegister(REG_OLATA, static_cast<uint8_t>(nextOlat & 0xFFU));
    } else if (touchB) {
        ok = writeRegister(REG_OLATB, static_cast<uint8_t>((nextOlat >> 8U) & 0xFFU));
    }

    if (ok) {
        olat_ = nextOlat;
    }
    return ok;
}

bool MCP23017::readPort(uint16_t& outValues) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    uint8_t buf[2] = {0, 0};
    if (!readRegisters(REG_GPIOA, buf, sizeof(buf))) {
        return false;
    }
    outValues = static_cast<uint16_t>(buf[0] | (static_cast<uint16_t>(buf[1]) << 8U));
    return true;
}

bool MCP23017::attachPinInterrupt(uint8_t pin,
                                  Pin::InterruptMode mode,
                                  Pin::InterruptCallback callback,
                                  void* user_ctx) {
    if (pin >= PIN_COUNT || callback == nullptr || mode == Pin::InterruptMode::Disable) {
        return false;
    }
    if (!supportsPinInterrupt()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    const uint16_t bit = static_cast<uint16_t>(1U << pin);
    const uint16_t nextGpinten = static_cast<uint16_t>(gpinten_ & ~bit);
    if (nextGpinten != gpinten_) {
        const bool portB = (pin >= 8);
        const uint8_t reg = portB ? REG_GPINTENB : REG_GPINTENA;
        const uint8_t shift = portB ? 8 : 0;
        if (!writeRegister(reg, static_cast<uint8_t>((nextGpinten >> shift) & 0xFFU))) {
            return false;
        }
        gpinten_ = nextGpinten;
    }

    InterruptSlot& slot = interruptSlots_[pin];
    slot.mode = mode;
    slot.callback = callback;
    slot.userCtx = user_ctx;
    slot.attached = true;
    slot.enabled = false;
    return true;
}

bool MCP23017::detachPinInterrupt(uint8_t pin) {
    if (pin >= PIN_COUNT) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    InterruptSlot& slot = interruptSlots_[pin];
    slot.mode = Pin::InterruptMode::Disable;
    slot.callback = nullptr;
    slot.userCtx = nullptr;
    slot.attached = false;
    slot.enabled = false;

    const uint16_t bit = static_cast<uint16_t>(1U << pin);
    if (!initialized_ || (gpinten_ & bit) == 0) {
        return true;
    }

    const uint16_t nextGpinten = static_cast<uint16_t>(gpinten_ & ~bit);
    const bool portB = (pin >= 8);
    const uint8_t reg = portB ? REG_GPINTENB : REG_GPINTENA;
    const uint8_t shift = portB ? 8 : 0;
    if (!writeRegister(reg, static_cast<uint8_t>((nextGpinten >> shift) & 0xFFU))) {
        return false;
    }
    gpinten_ = nextGpinten;
    return true;
}

bool MCP23017::enablePinInterrupt(uint8_t pin) {
    if (pin >= PIN_COUNT) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    InterruptSlot& slot = interruptSlots_[pin];
    if (!slot.attached || slot.callback == nullptr) {
        return false;
    }

    const uint16_t bit = static_cast<uint16_t>(1U << pin);
    const uint16_t nextGpinten = static_cast<uint16_t>(gpinten_ | bit);
    const bool portB = (pin >= 8);
    const uint8_t reg = portB ? REG_GPINTENB : REG_GPINTENA;
    const uint8_t shift = portB ? 8 : 0;
    if (!writeRegister(reg, static_cast<uint8_t>((nextGpinten >> shift) & 0xFFU))) {
        return false;
    }
    gpinten_ = nextGpinten;
    slot.enabled = true;
    return true;
}

bool MCP23017::disablePinInterrupt(uint8_t pin) {
    if (pin >= PIN_COUNT) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    InterruptSlot& slot = interruptSlots_[pin];
    slot.enabled = false;

    const uint16_t bit = static_cast<uint16_t>(1U << pin);
    if (!initialized_ || (gpinten_ & bit) == 0) {
        return true;
    }

    const uint16_t nextGpinten = static_cast<uint16_t>(gpinten_ & ~bit);
    const bool portB = (pin >= 8);
    const uint8_t reg = portB ? REG_GPINTENB : REG_GPINTENA;
    const uint8_t shift = portB ? 8 : 0;
    if (!writeRegister(reg, static_cast<uint8_t>((nextGpinten >> shift) & 0xFFU))) {
        return false;
    }
    gpinten_ = nextGpinten;
    return true;
}

bool MCP23017::handleInterrupt() {
    struct DispatchEntry {
        Pin::InterruptCallback callback {nullptr};
        void* userCtx {nullptr};
        bool level {false};
    };

    DispatchEntry dispatches[PIN_COUNT * 2];
    size_t dispatchCount = 0;

    auto matchesMode = [](Pin::InterruptMode mode, bool newLevel) {
        switch (mode) {
            case Pin::InterruptMode::Rising:  return newLevel;
            case Pin::InterruptMode::Falling: return !newLevel;
            case Pin::InterruptMode::AnyEdge: return true;
            case Pin::InterruptMode::Disable:
            default:                          return false;
        }
    };

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_) {
            return false;
        }

        // Single 6-byte burst read: INTFA, INTFB, INTCAPA, INTCAPB, GPIOA, GPIOB
        uint8_t buf[6] = {0};
        if (!readRegisters(REG_INTFA, buf, sizeof(buf))) {
            return false;
        }

        const uint16_t intf = static_cast<uint16_t>(buf[0] | (static_cast<uint16_t>(buf[1]) << 8U));
        const uint16_t intcap = static_cast<uint16_t>(buf[2] | (static_cast<uint16_t>(buf[3]) << 8U));
        const uint16_t gpio = static_cast<uint16_t>(buf[4] | (static_cast<uint16_t>(buf[5]) << 8U));
        const uint16_t changedSinceLast = static_cast<uint16_t>(gpio ^ lastGpio_);
        lastGpio_ = gpio;

        for (uint8_t pin = 0; pin < PIN_COUNT; ++pin) {
            const InterruptSlot& slot = interruptSlots_[pin];
            if (!slot.attached || !slot.enabled || slot.callback == nullptr) {
                continue;
            }
            const uint16_t bit = static_cast<uint16_t>(1U << pin);
            const bool capLevel = (intcap & bit) != 0;
            const bool curLevel = (gpio & bit) != 0;

            if ((intf & bit) != 0) {
                if (matchesMode(slot.mode, capLevel) && dispatchCount < (PIN_COUNT * 2)) {
                    dispatches[dispatchCount++] = {slot.callback, slot.userCtx, capLevel};
                }
                if (curLevel != capLevel && matchesMode(slot.mode, curLevel) && dispatchCount < (PIN_COUNT * 2)) {
                    dispatches[dispatchCount++] = {slot.callback, slot.userCtx, curLevel};
                }
            } else if ((changedSinceLast & bit) != 0) {
                if ((gpinten_ & bit) != 0 && matchesMode(slot.mode, curLevel) && dispatchCount < (PIN_COUNT * 2)) {
                    dispatches[dispatchCount++] = {slot.callback, slot.userCtx, curLevel};
                }
            }
        }
    }

    for (size_t i = 0; i < dispatchCount; ++i) {
        dispatches[i].callback(dispatches[i].level, false, dispatches[i].userCtx);
    }
    return true;
}

} // namespace Generic
} // namespace Stepper
