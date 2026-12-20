#include "QuadratureEncoder.hpp"

#include "../Generic/Log.hpp"

namespace Stepper {
namespace ESP32 {

QuadratureEncoder::QuadratureEncoder(Generic::Pin& pinA,
                                     Generic::Pin& pinB,
                                     Generic::Switch* button,
                                     uint8_t stepsPerDetent)
        : Generic::QuadratureEncoder(pinA, pinB, button, stepsPerDetent),
          gpioA_(static_cast<gpio_num_t>(pinA_.getPin())),
          gpioB_(static_cast<gpio_num_t>(pinB_.getPin())),
          useNativeIsr_(pinA_.isNative() && pinB_.isNative()) {
}

QuadratureEncoder::QuadratureEncoder(Generic::Pin& pinA,
                                     Generic::Pin& pinB,
                                     Generic::Switch& button,
                                     uint8_t stepsPerDetent)
        : QuadratureEncoder(pinA, pinB, &button, stepsPerDetent) {
}

QuadratureEncoder::~QuadratureEncoder() {
    if (initialized_) {
        portENTER_CRITICAL(&mux_);
        enabled_ = false;
        portEXIT_CRITICAL(&mux_);

        if (useNativeIsr_) {
            gpio_intr_disable(gpioA_);
            gpio_intr_disable(gpioB_);
            gpio_isr_handler_remove(gpioA_);
            gpio_isr_handler_remove(gpioB_);
        } else {
            pinA_.detachInterrupt();
            pinB_.detachInterrupt();
        }
        initialized_ = false;
    }

    unregisterCallback();

    TaskHandle_t handle = taskHandle_.exchange(nullptr, std::memory_order_acq_rel);
    if (handle != nullptr) {
        stopTask_.store(true, std::memory_order_release);
        xTaskNotifyGive(handle);

        for (int i = 0; i < 50 && !taskExited_.load(std::memory_order_acquire); ++i) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        if (!taskExited_.load(std::memory_order_acquire)) {
            vTaskDelete(handle);
        }
    }
}

bool QuadratureEncoder::init() {
    if (initialized_) {
        return true;
    }

    if (&pinA_ == &pinB_) {
        LOG_ERROR("QuadratureEncoder: pinA and pinB cannot be the same Pin instance");
        return false;
    }

    if (pinA_.isNative() != pinB_.isNative()) {
        LOG_ERROR("QuadratureEncoder: pinA and pinB must both be native or both be expander pins");
        return false;
    }

    if (!useNativeIsr_) {
        if (!pinA_.supportsInterrupt() || !pinB_.supportsInterrupt()) {
            LOG_ERROR("QuadratureEncoder: expander pins must support interrupts");
            return false;
        }

        portENTER_CRITICAL(&mux_);
        enabled_ = false;
        portEXIT_CRITICAL(&mux_);

        if (!pinA_.attachInterrupt(Generic::Pin::InterruptMode::AnyEdge, QuadratureEncoder::expanderEdgeHandler, this)) {
            LOG_ERROR("QuadratureEncoder: failed to attach interrupt on pinA (%u)", pinA_.getPin());
            return false;
        }

        if (!pinB_.attachInterrupt(Generic::Pin::InterruptMode::AnyEdge, QuadratureEncoder::expanderEdgeHandler, this)) {
            LOG_ERROR("QuadratureEncoder: failed to attach interrupt on pinB (%u)", pinB_.getPin());
            pinA_.detachInterrupt();
            return false;
        }

        const uint8_t ab = readAbState();
        portENTER_CRITICAL(&mux_);
        decoder_.reset(ab);
        delta_.store(0, std::memory_order_release);
        callbackDelta_.store(0, std::memory_order_release);
        initialized_ = true;
        enabled_ = true;
        portEXIT_CRITICAL(&mux_);

        if (!pinA_.enableInterrupt() || !pinB_.enableInterrupt()) {
            LOG_ERROR("QuadratureEncoder: failed to enable interrupts on expander pins");
            portENTER_CRITICAL(&mux_);
            enabled_ = false;
            initialized_ = false;
            portEXIT_CRITICAL(&mux_);
            pinA_.detachInterrupt();
            pinB_.detachInterrupt();
            return false;
        }

        return true;
    }

    if (gpioA_ == gpioB_) {
        LOG_ERROR("QuadratureEncoder: pinA and pinB cannot share GPIO %u", pinA_.getPin());
        return false;
    }

    // Install GPIO ISR service once (ESP-IDF returns ESP_ERR_INVALID_STATE if already installed)
    static bool isrServiceInstalled = false;
    if (!isrServiceInstalled) {
        esp_err_t err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            LOG_ERROR("QuadratureEncoder: gpio_install_isr_service failed (%d)", static_cast<int>(err));
            return false;
        }
        isrServiceInstalled = true;
    }

    // Keep enabled_ false while attaching handlers because gpio_isr_handler_add enables interrupts.
    portENTER_CRITICAL(&mux_);
    enabled_ = false;
    portEXIT_CRITICAL(&mux_);

    esp_err_t err = gpio_set_intr_type(gpioA_, GPIO_INTR_ANYEDGE);
    if (err != ESP_OK) {
        LOG_ERROR("QuadratureEncoder: gpio_set_intr_type failed for GPIO %u (%d)", pinA_.getPin(), static_cast<int>(err));
        return false;
    }

    err = gpio_set_intr_type(gpioB_, GPIO_INTR_ANYEDGE);
    if (err != ESP_OK) {
        LOG_ERROR("QuadratureEncoder: gpio_set_intr_type failed for GPIO %u (%d)", pinB_.getPin(), static_cast<int>(err));
        return false;
    }

    err = gpio_isr_handler_add(gpioA_, QuadratureEncoder::isrHandler, this);
    if (err != ESP_OK) {
        LOG_ERROR("QuadratureEncoder: gpio_isr_handler_add failed for GPIO %u (%d)", pinA_.getPin(), static_cast<int>(err));
        return false;
    }

    err = gpio_isr_handler_add(gpioB_, QuadratureEncoder::isrHandler, this);
    if (err != ESP_OK) {
        LOG_ERROR("QuadratureEncoder: gpio_isr_handler_add failed for GPIO %u (%d)", pinB_.getPin(), static_cast<int>(err));
        gpio_intr_disable(gpioA_);
        gpio_isr_handler_remove(gpioA_);
        return false;
    }

    portENTER_CRITICAL(&mux_);
    decoder_.reset(readAbStateRaw());
    delta_.store(0, std::memory_order_release);
    callbackDelta_.store(0, std::memory_order_release);
    initialized_ = true;
    enabled_ = true;
    portEXIT_CRITICAL(&mux_);

    err = gpio_intr_enable(gpioA_);
    if (err != ESP_OK) {
        LOG_ERROR("QuadratureEncoder: gpio_intr_enable failed for GPIO %u (%d)", pinA_.getPin(), static_cast<int>(err));
        portENTER_CRITICAL(&mux_);
        enabled_ = false;
        initialized_ = false;
        portEXIT_CRITICAL(&mux_);
        gpio_intr_disable(gpioA_);
        gpio_intr_disable(gpioB_);
        gpio_isr_handler_remove(gpioA_);
        gpio_isr_handler_remove(gpioB_);
        return false;
    }

    err = gpio_intr_enable(gpioB_);
    if (err != ESP_OK) {
        LOG_ERROR("QuadratureEncoder: gpio_intr_enable failed for GPIO %u (%d)", pinB_.getPin(), static_cast<int>(err));
        portENTER_CRITICAL(&mux_);
        enabled_ = false;
        initialized_ = false;
        portEXIT_CRITICAL(&mux_);
        gpio_intr_disable(gpioA_);
        gpio_intr_disable(gpioB_);
        gpio_isr_handler_remove(gpioA_);
        gpio_isr_handler_remove(gpioB_);
        return false;
    }

    return true;
}

void QuadratureEncoder::enableInterrupt() {
    if (!initialized_ && !init()) {
        return;
    }
    if (!enabled_) {
        if (useNativeIsr_) {
            portENTER_CRITICAL(&mux_);
            decoder_.reset(readAbStateRaw());
            enabled_ = true;
            portEXIT_CRITICAL(&mux_);

            esp_err_t errA = gpio_intr_enable(gpioA_);
            esp_err_t errB = gpio_intr_enable(gpioB_);
            if (errA != ESP_OK || errB != ESP_OK) {
                LOG_ERROR("QuadratureEncoder: gpio_intr_enable failed (%d, %d)",
                          static_cast<int>(errA), static_cast<int>(errB));
            }
        } else {
            const uint8_t ab = readAbState();
            portENTER_CRITICAL(&mux_);
            decoder_.reset(ab);
            enabled_ = true;
            portEXIT_CRITICAL(&mux_);

            if (!pinA_.enableInterrupt() || !pinB_.enableInterrupt()) {
                LOG_ERROR("QuadratureEncoder: failed to enable expander interrupts");
            }
        }
    }
}

void QuadratureEncoder::disableInterrupt() {
    if (initialized_ && enabled_) {
        if (useNativeIsr_) {
            gpio_intr_disable(gpioA_);
            gpio_intr_disable(gpioB_);
        } else {
            pinA_.disableInterrupt();
            pinB_.disableInterrupt();
        }
        portENTER_CRITICAL(&mux_);
        enabled_ = false;
        portEXIT_CRITICAL(&mux_);
    }
}

void QuadratureEncoder::setStepsPerDetent(uint8_t stepsPerDetent) {
    portENTER_CRITICAL(&mux_);
    decoder_.setStepsPerDetent(stepsPerDetent);
    portEXIT_CRITICAL(&mux_);
}

void QuadratureEncoder::reset(int32_t position) {
    const uint8_t ab = useNativeIsr_ ? readAbStateRaw() : readAbState();
    portENTER_CRITICAL(&mux_);
    position_.store(position, std::memory_order_release);
    delta_.store(0, std::memory_order_release);
    callbackDelta_.store(0, std::memory_order_release);
    decoder_.reset(ab);
    portEXIT_CRITICAL(&mux_);
}

void QuadratureEncoder::onCallbackRegistered() {
    enableInterrupt();
    if (!initialized_) {
        return;
    }
    if (taskHandle_.load(std::memory_order_acquire) == nullptr) {
        callbackDelta_.store(0, std::memory_order_release);
        stopTask_.store(false, std::memory_order_release);
        taskExited_.store(false, std::memory_order_release);

        TaskHandle_t createdHandle = nullptr;
        BaseType_t taskCreated = xTaskCreatePinnedToCore(
            QuadratureEncoder::task,
            "EncoderTask",
            4096,
            this,
            configMAX_PRIORITIES - 2,
            &createdHandle,
            1
        );
        if (taskCreated != pdPASS || createdHandle == nullptr) {
            LOG_ERROR("QuadratureEncoder: failed to create callback task for GPIO %u/%u",
                      pinA_.getPin(), pinB_.getPin());
            return;
        }
        taskHandle_.store(createdHandle, std::memory_order_release);
    }
}

uint8_t IRAM_ATTR QuadratureEncoder::readAbStateRaw() const {
    const uint8_t a = gpio_get_level(gpioA_) ? 1U : 0U;
    const uint8_t b = gpio_get_level(gpioB_) ? 1U : 0U;
    return static_cast<uint8_t>((a << 1U) | b);
}

void IRAM_ATTR QuadratureEncoder::isrHandler(void* args) {
    QuadratureEncoder* self = static_cast<QuadratureEncoder*>(args);
    if (self == nullptr || !self->enabled_) {
        return;
    }

    const uint8_t ab = self->readAbStateRaw();

    portENTER_CRITICAL_ISR(&self->mux_);
    int32_t clicks = self->decoder_.update(ab);
    portEXIT_CRITICAL_ISR(&self->mux_);

    if (clicks != 0) {
        if (self->inverted_.load(std::memory_order_relaxed)) {
            clicks = -clicks;
        }
        self->position_.fetch_add(clicks, std::memory_order_acq_rel);
        self->delta_.fetch_add(clicks, std::memory_order_acq_rel);

        TaskHandle_t task = self->taskHandle_.load(std::memory_order_acquire);
        if (task != nullptr) {
            self->callbackDelta_.fetch_add(clicks, std::memory_order_acq_rel);
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            vTaskNotifyGiveFromISR(task, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
}

void QuadratureEncoder::expanderEdgeHandler(bool /*level*/, bool fromIsr, void* args) {
    QuadratureEncoder* self = static_cast<QuadratureEncoder*>(args);
    if (self == nullptr || !self->enabled_ || fromIsr) {
        return;
    }

    const uint8_t ab = self->readAbState();

    portENTER_CRITICAL(&self->mux_);
    int32_t clicks = self->decoder_.update(ab);
    portEXIT_CRITICAL(&self->mux_);

    if (clicks != 0) {
        if (self->inverted_.load(std::memory_order_relaxed)) {
            clicks = -clicks;
        }
        self->position_.fetch_add(clicks, std::memory_order_acq_rel);
        self->delta_.fetch_add(clicks, std::memory_order_acq_rel);

        TaskHandle_t task = self->taskHandle_.load(std::memory_order_acquire);
        if (task != nullptr) {
            self->callbackDelta_.fetch_add(clicks, std::memory_order_acq_rel);
            xTaskNotifyGive(task);
        }
    }
}

void QuadratureEncoder::task(void* args) {
    QuadratureEncoder* self = static_cast<QuadratureEncoder*>(args);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (self->stopTask_.load(std::memory_order_acquire)) {
            break;
        }
        const int32_t delta = self->callbackDelta_.exchange(0, std::memory_order_acq_rel);
        if (delta != 0) {
            const int32_t pos = self->position_.load(std::memory_order_acquire);
            self->triggerCallback(delta, pos);
        }
    }
    self->taskExited_.store(true, std::memory_order_release);
    vTaskDelete(nullptr);
}

} // namespace ESP32
} // namespace Stepper
