#ifndef STEPPER_SWITCH_ESP32_HPP
#define STEPPER_SWITCH_ESP32_HPP

#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "../Generic/Switch.hpp"

namespace Stepper {
namespace ESP32 {

class Switch : public virtual Generic::Switch {
public:
    using ISRCallback = void (*)(Edge edge, void* user_ctx);

    Switch() = delete;
    explicit Switch(Generic::Pin& pin);
    ~Switch() override;

    bool init();
    void enableInterrupt() override;
    void disableInterrupt() override;

protected:
    static void IRAM_ATTR isrHandler(void* args);
    static void task(void* args);

    gpio_num_t gpioNum_;
    bool initialized_ {false};
    volatile bool enabled_ {false};

    QueueHandle_t eventQueue_ {nullptr};
    TaskHandle_t taskHandle_ {nullptr};
};

} // namespace ESP32
} // namespace Stepper

#endif // STEPPER_SWITCH_ESP32_HPP
