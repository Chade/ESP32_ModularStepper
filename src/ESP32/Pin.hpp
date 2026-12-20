#ifndef STEPPER_PIN_ESP32_HPP
#define STEPPER_PIN_ESP32_HPP

#include <driver/gpio.h>
#include <esp_attr.h>

#include "../Generic/Pin.hpp"

namespace Stepper {
namespace ESP32 {
    class Pin : public Generic::Pin {
    public:
        Pin() = delete;
        explicit Pin(int8_t pin, IoMode mode = IoMode::Input_Output, PullMode pullMode = PullMode::Floating);
        explicit Pin(uint8_t pin, bool inverse, IoMode mode = IoMode::Input_Output, PullMode pullMode = PullMode::Floating);
        ~Pin() override;

        void setIoMode(IoMode mode) override;
        void setPullMode(PullMode pullMode) override;
        bool isEnabled() const override;
        bool isDisabled() const override;
        void enable() override;
        void disable() override;
        void setLevel(bool level) override;
        bool getLevel() const override;

        bool isNative() const override { return true; }
        bool supportsInterrupt() const override { return true; }
        bool attachInterrupt(InterruptMode mode, InterruptCallback callback, void* user_ctx = nullptr) override;
        bool detachInterrupt() override;
        bool enableInterrupt() override;
        bool disableInterrupt() override;

    private:
        static void IRAM_ATTR isrHandler(void* args);

        gpio_num_t gpioNum_ {GPIO_NUM_NC};
        bool intrAttached_ {false};
        volatile bool intrEnabled_ {false};
        InterruptCallback intrCallback_ {nullptr};
        void* intrUserCtx_ {nullptr};
    };
} // namespace ESP32
} // namespace Stepper



#endif // STEPPER_PIN_ESP32_HPP