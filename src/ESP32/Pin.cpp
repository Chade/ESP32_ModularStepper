#include <driver/gpio.h>

#include "Pin.hpp"
#include "../Generic/Log.hpp"

namespace Stepper {
namespace ESP32 {

    Pin::Pin(int8_t pin,IoMode ioMode, PullMode pullMode)
            : Generic::Pin(pin, ioMode, pullMode),
              gpioNum_(static_cast<gpio_num_t>(gpio_)) {
        ESP_ERROR_CHECK(gpio_reset_pin(gpioNum_));
        setIoMode(ioMode);
        setPullMode(pullMode);
    }

    Pin::Pin(uint8_t pin, bool inverse,IoMode ioMode, PullMode pullMode)
            : Generic::Pin(pin, inverse, ioMode, pullMode),
              gpioNum_(static_cast<gpio_num_t>(gpio_)) {
        ESP_ERROR_CHECK(gpio_reset_pin(gpioNum_));
        setIoMode(ioMode);
        setPullMode(pullMode);
    }

    Pin::~Pin() {
        detachInterrupt();
    }

    void Pin::setIoMode(IoMode mode) {
        gpio_mode_t gpioMode;
        switch(mode) {
            case IoMode::Disable:
                gpioMode = GPIO_MODE_DISABLE;
                break;
            case IoMode::Input:
                gpioMode = GPIO_MODE_INPUT;
                break;
            case IoMode::Output:
                gpioMode = GPIO_MODE_OUTPUT;
                break;
            case IoMode::Input_Output:
                gpioMode = GPIO_MODE_INPUT_OUTPUT;
                break;
        }
        ESP_ERROR_CHECK(gpio_set_direction(gpioNum_, gpioMode));
        ioMode_ = mode;
    }

    void Pin::setPullMode(PullMode pullMode) {
        gpio_pull_mode_t gpioPullMode;
        switch (pullMode) {
            case PullMode::PullUp:
                gpioPullMode = GPIO_PULLUP_ONLY;
                break;
            case PullMode::PullDown:
                gpioPullMode = GPIO_PULLDOWN_ONLY;
                break;
            case PullMode::Floating:
                gpioPullMode = GPIO_FLOATING;
                break;
        }
        ESP_ERROR_CHECK(gpio_set_pull_mode(gpioNum_, gpioPullMode));
        pullMode_ = pullMode;
    }

    bool Pin::isEnabled() const {
        uint32_t level = gpio_get_level(gpioNum_);
        return (level == enableLevel_);
    }

    bool Pin::isDisabled() const {
        uint32_t level = gpio_get_level(gpioNum_);
        return (level != enableLevel_);
    }

    void Pin::enable() {
        ESP_ERROR_CHECK(gpio_set_level(gpioNum_, enableLevel_));
    }

    void Pin::disable() {
        ESP_ERROR_CHECK(gpio_set_level(gpioNum_, !enableLevel_));
    }

    void Pin::setLevel(bool level) {
        ESP_ERROR_CHECK(gpio_set_level(gpioNum_, level));
    }

    bool Pin::getLevel() const{
        uint32_t level = gpio_get_level(gpioNum_);
        return level;
    }

    bool Pin::attachInterrupt(InterruptMode mode, InterruptCallback callback, void* user_ctx) {
        if (callback == nullptr || mode == InterruptMode::Disable) {
            return false;
        }

        gpio_int_type_t intrType = GPIO_INTR_DISABLE;
        switch (mode) {
            case InterruptMode::Rising:
                intrType = GPIO_INTR_POSEDGE;
                break;
            case InterruptMode::Falling:
                intrType = GPIO_INTR_NEGEDGE;
                break;
            case InterruptMode::AnyEdge:
                intrType = GPIO_INTR_ANYEDGE;
                break;
            case InterruptMode::Disable:
            default:
                return false;
        }

        static bool isrServiceInstalled = false;
        if (!isrServiceInstalled) {
            esp_err_t err = gpio_install_isr_service(0);
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
                LOG_ERROR("Pin: gpio_install_isr_service failed (%d)", static_cast<int>(err));
                return false;
            }
            isrServiceInstalled = true;
        }

        intrEnabled_ = false;
        intrCallback_ = callback;
        intrUserCtx_ = user_ctx;

        esp_err_t err = gpio_set_intr_type(gpioNum_, intrType);
        if (err != ESP_OK) {
            LOG_ERROR("Pin: gpio_set_intr_type failed for GPIO %u (%d)", gpio_, static_cast<int>(err));
            intrCallback_ = nullptr;
            intrUserCtx_ = nullptr;
            return false;
        }

        if (!intrAttached_) {
            err = gpio_isr_handler_add(gpioNum_, Pin::isrHandler, this);
            if (err != ESP_OK) {
                LOG_ERROR("Pin: gpio_isr_handler_add failed for GPIO %u (%d)", gpio_, static_cast<int>(err));
                intrCallback_ = nullptr;
                intrUserCtx_ = nullptr;
                return false;
            }
            intrAttached_ = true;
        }

        // Default to disabled until enableInterrupt() is called
        err = gpio_intr_disable(gpioNum_);
        if (err != ESP_OK) {
            LOG_ERROR("Pin: gpio_intr_disable failed for GPIO %u (%d)", gpio_, static_cast<int>(err));
            gpio_isr_handler_remove(gpioNum_);
            intrAttached_ = false;
            intrCallback_ = nullptr;
            intrUserCtx_ = nullptr;
            return false;
        }

        return true;
    }

    bool Pin::detachInterrupt() {
        if (!intrAttached_ && intrCallback_ == nullptr) {
            return true;
        }
        intrEnabled_ = false;
        if (intrAttached_) {
            gpio_intr_disable(gpioNum_);
            gpio_isr_handler_remove(gpioNum_);
            intrAttached_ = false;
        }
        intrCallback_ = nullptr;
        intrUserCtx_ = nullptr;
        return true;
    }

    bool Pin::enableInterrupt() {
        if (!intrAttached_) {
            return false;
        }
        intrEnabled_ = true;
        esp_err_t err = gpio_intr_enable(gpioNum_);
        if (err != ESP_OK) {
            intrEnabled_ = false;
            LOG_ERROR("Pin: gpio_intr_enable failed for GPIO %u (%d)", gpio_, static_cast<int>(err));
            return false;
        }
        return true;
    }

    bool Pin::disableInterrupt() {
        if (!intrAttached_) {
            return false;
        }
        esp_err_t err = gpio_intr_disable(gpioNum_);
        intrEnabled_ = false;
        if (err != ESP_OK) {
            LOG_ERROR("Pin: gpio_intr_disable failed for GPIO %u (%d)", gpio_, static_cast<int>(err));
            return false;
        }
        return true;
    }

    void IRAM_ATTR Pin::isrHandler(void* args) {
        Pin* self = static_cast<Pin*>(args);
        if (self == nullptr || !self->intrEnabled_) {
            return;
        }
        InterruptCallback cb = self->intrCallback_;
        if (cb != nullptr) {
            const bool level = (gpio_get_level(self->gpioNum_) != 0);
            cb(level, true, self->intrUserCtx_);
        }
    }
} // namespace ESP32
} // namespace Stepper
