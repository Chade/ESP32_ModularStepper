#ifndef STEPPER_QUADRATURE_ENCODER_ESP32_HPP
#define STEPPER_QUADRATURE_ENCODER_ESP32_HPP

#include <atomic>
#include <cstdint>

#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "../Generic/QuadratureEncoder.hpp"

namespace Stepper {
namespace ESP32 {

class QuadratureEncoder : public Generic::QuadratureEncoder {
public:
    QuadratureEncoder() = delete;
    QuadratureEncoder(Generic::Pin& pinA,
                      Generic::Pin& pinB,
                      Generic::Switch* button = nullptr,
                      uint8_t stepsPerDetent = 4);
    QuadratureEncoder(Generic::Pin& pinA,
                      Generic::Pin& pinB,
                      Generic::Switch& button,
                      uint8_t stepsPerDetent = 4);
    ~QuadratureEncoder() override;

    bool init() override;
    void enableInterrupt() override;
    void disableInterrupt() override;

    void setStepsPerDetent(uint8_t stepsPerDetent) override;
    void reset(int32_t position = 0) override;

protected:
    void onCallbackRegistered() override;

    uint8_t IRAM_ATTR readAbStateRaw() const;
    static void IRAM_ATTR isrHandler(void* args);
    static void expanderEdgeHandler(bool level, bool fromIsr, void* args);
    static void task(void* args);

    gpio_num_t gpioA_;
    gpio_num_t gpioB_;
    bool useNativeIsr_ {false};
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    bool initialized_ {false};
    volatile bool enabled_ {false};

    std::atomic<int32_t> callbackDelta_ {0};
    std::atomic<TaskHandle_t> taskHandle_ {nullptr};
    std::atomic<bool> stopTask_ {false};
    std::atomic<bool> taskExited_ {false};
};

} // namespace ESP32
} // namespace Stepper

#endif // STEPPER_QUADRATURE_ENCODER_ESP32_HPP
