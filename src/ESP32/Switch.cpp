#include <driver/gpio.h>

#include "Switch.hpp"
#include "../Generic/Log.hpp"

namespace Stepper {
namespace ESP32 {

Switch::Switch(Generic::Pin& pin)
        : Generic::Switch(pin) {
}

Switch::~Switch() {
    if (initialized_) {
        enabled_ = false;
        gpio_num_t gpioNum = static_cast<gpio_num_t>(pin_.getPin());
        gpio_intr_disable(gpioNum);
        gpio_isr_handler_remove(gpioNum);

        if (taskHandle_ != nullptr) {
            TaskHandle_t handle = taskHandle_;
            taskHandle_ = nullptr;
            vTaskDelete(handle);
        }
        if (eventQueue_ != nullptr) {
            vQueueDelete(eventQueue_);
            eventQueue_ = nullptr;
        }
        initialized_ = false;
    }
}

bool Switch::init() {
    if (initialized_) {
        return true;
    }

    eventQueue_ = xQueueCreate(16, sizeof(Edge));
    if (eventQueue_ == nullptr) {
        LOG_ERROR("Switch: failed to create event queue for GPIO %u", pin_.getPin());
        return false;
    }

    BaseType_t taskCreated = xTaskCreatePinnedToCore(
        Switch::task,
        "SwitchTask",
        4096,
        this,
        configMAX_PRIORITIES - 2,
        &taskHandle_,
        1
    );
    if (taskCreated != pdPASS) {
        taskHandle_ = nullptr;
        vQueueDelete(eventQueue_);
        eventQueue_ = nullptr;
        LOG_ERROR("Switch: failed to create task for GPIO %u", pin_.getPin());
        return false;
    }

    auto cleanupResources = [this]() {
        if (taskHandle_ != nullptr) {
            TaskHandle_t handle = taskHandle_;
            taskHandle_ = nullptr;
            vTaskDelete(handle);
        }
        if (eventQueue_ != nullptr) {
            vQueueDelete(eventQueue_);
            eventQueue_ = nullptr;
        }
    };

    // Install GPIO ISR service once (ESP-IDF logs an error if called again)
    static bool isrServiceInstalled = false;
    if (!isrServiceInstalled) {
        esp_err_t err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            LOG_ERROR("Switch: gpio_install_isr_service failed (%d)", static_cast<int>(err));
            cleanupResources();
            return false;
        }
        isrServiceInstalled = true;
    }

    gpio_num_t gpioNum = static_cast<gpio_num_t>(pin_.getPin());
    esp_err_t err = gpio_set_intr_type(gpioNum, GPIO_INTR_ANYEDGE);
    if (err != ESP_OK) {
        LOG_ERROR("Switch: gpio_set_intr_type failed for GPIO %u (%d)", pin_.getPin(), static_cast<int>(err));
        cleanupResources();
        return false;
    }

    err = gpio_isr_handler_add(gpioNum, Switch::isrHandler, this);
    if (err != ESP_OK) {
        LOG_ERROR("Switch: gpio_isr_handler_add failed for GPIO %u (%d)", pin_.getPin(), static_cast<int>(err));
        cleanupResources();
        return false;
    }

    // Default to disabled until enableInterrupt() is called
    err = gpio_intr_disable(gpioNum);
    if (err != ESP_OK) {
        LOG_ERROR("Switch: gpio_intr_disable failed for GPIO %u (%d)", pin_.getPin(), static_cast<int>(err));
        gpio_isr_handler_remove(gpioNum);
        cleanupResources();
        return false;
    }

    enabled_ = false;
    initialized_ = true;
    return true;
}

void Switch::enableInterrupt() {
    if (!initialized_ && !init()) {
        return;
    }
    if (!enabled_) {
        esp_err_t err = gpio_intr_enable(static_cast<gpio_num_t>(pin_.getPin()));
        if (err == ESP_OK) {
            enabled_ = true;
        } else {
            LOG_ERROR("Switch: gpio_intr_enable failed for GPIO %u (%d)", pin_.getPin(), static_cast<int>(err));
        }
    }
}

void Switch::disableInterrupt() {
    if (initialized_ && enabled_) {
        gpio_intr_disable(static_cast<gpio_num_t>(pin_.getPin()));
        enabled_ = false;
    }
}

void IRAM_ATTR Switch::isrHandler(void* args) {
    Switch* self = static_cast<Switch*>(args);
    if (!self->enabled_) {
        return;
    }

    int level = gpio_get_level(static_cast<gpio_num_t>(self->pin_.getPin()));
    Edge edge = (level != 0) ? Edge::Rising : Edge::Falling;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(self->eventQueue_, &edge, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void Switch::task(void* args) {
    Switch* self = static_cast<Switch*>(args);
    Edge edge;
    for (;;) {
        if (xQueueReceive(self->eventQueue_, &edge, portMAX_DELAY) == pdTRUE) {
            if (self->debounce_us_ > 0) {
                // Settling-based debounce: wait until no new edges arrive for debounce_us_,
                // then evaluate the final settled pin level so bounce edges are never lost.
                TickType_t debounceTicks = pdMS_TO_TICKS((self->debounce_us_ + 999) / 1000);
                if (debounceTicks == 0) {
                    debounceTicks = 1;
                }
                while (xQueueReceive(self->eventQueue_, &edge, debounceTicks) == pdTRUE) {
                    // Drain bouncing edges until the signal settles
                }
                int settledLevel = gpio_get_level(static_cast<gpio_num_t>(self->pin_.getPin()));
                edge = (settledLevel != 0) ? Edge::Rising : Edge::Falling;
            }
            self->triggerCallback(edge);
        }
    }
}

} // namespace ESP32
} // namespace Stepper
