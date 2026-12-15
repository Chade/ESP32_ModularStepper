#ifndef STEPPER_QUADRATURE_ENCODER_MOCK_HPP
#define STEPPER_QUADRATURE_ENCODER_MOCK_HPP

#include "Generic/QuadratureEncoder.hpp"
#include "StepperPin_Mock.hpp"
#include "StepperSwitch_Mock.hpp"

namespace Stepper {
namespace Mock {

class QuadratureEncoder : public Generic::QuadratureEncoder {
public:
    QuadratureEncoder() = delete;
    QuadratureEncoder(Generic::Pin& pinA,
                      Generic::Pin& pinB,
                      Generic::Switch* button = nullptr,
                      uint8_t stepsPerDetent = 4)
            : Generic::QuadratureEncoder(pinA, pinB, button, stepsPerDetent) {}

    QuadratureEncoder(Generic::Pin& pinA,
                      Generic::Pin& pinB,
                      Generic::Switch& button,
                      uint8_t stepsPerDetent = 4)
            : Generic::QuadratureEncoder(pinA, pinB, &button, stepsPerDetent) {}

    bool init() override {
        initialized_ = true;
        enabled_ = true;
        decoder_.reset(readAbState());
        return true;
    }

    void enableInterrupt() override {
        if (!initialized_) {
            init();
            return;
        }
        if (!enabled_) {
            decoder_.reset(readAbState());
            enabled_ = true;
        }
    }

    void disableInterrupt() override {
        enabled_ = false;
    }

    bool isInterruptEnabled() const {
        return enabled_;
    }

    int32_t simulateTransition(uint8_t abState) {
        pinA_.setLevel((abState & 0x02U) != 0);
        pinB_.setLevel((abState & 0x01U) != 0);
        if (!enabled_) {
            return 0;
        }
        return processSample(abState);
    }

    int32_t simulateState(bool a, bool b) {
        return simulateTransition(static_cast<uint8_t>((a ? 2U : 0U) | (b ? 1U : 0U)));
    }

    void simulateDetentCW() {
        static constexpr uint8_t kCwSeq[4] = {0b00, 0b10, 0b11, 0b01};
        const uint8_t cur = readAbState();
        uint8_t idx = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            if (kCwSeq[i] == cur) {
                idx = i;
                break;
            }
        }
        for (uint8_t step = 1; step <= 4; ++step) {
            simulateTransition(kCwSeq[(idx + step) & 0x03U]);
        }
    }

    void simulateDetentCCW() {
        static constexpr uint8_t kCwSeq[4] = {0b00, 0b10, 0b11, 0b01};
        const uint8_t cur = readAbState();
        uint8_t idx = 0;
        for (uint8_t i = 0; i < 4; ++i) {
            if (kCwSeq[i] == cur) {
                idx = i;
                break;
            }
        }
        for (uint8_t step = 1; step <= 4; ++step) {
            simulateTransition(kCwSeq[(idx + 4 - step) & 0x03U]);
        }
    }

private:
    bool initialized_ {false};
    bool enabled_ {true};
};

} // namespace Mock
} // namespace Stepper

#endif // STEPPER_QUADRATURE_ENCODER_MOCK_HPP
