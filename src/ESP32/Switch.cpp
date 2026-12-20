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
        pin_.detachInterrupt();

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

    if (!pin_.supportsInterrupt()) {
        LOG_ERROR("Switch: pin %u does not support interrupts", pin_.getPin());
        return false;
    }

    eventQueue_ = xQueueCreate(16, sizeof(Edge));
    if (eventQueue_ == nullptr) {
        LOG_ERROR("Switch: failed to create event queue for pin %u", pin_.getPin());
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
        LOG_ERROR("Switch: failed to create task for pin %u", pin_.getPin());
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

    if (!pin_.attachInterrupt(Generic::Pin::InterruptMode::AnyEdge, Switch::onPinEdge, this)) {
        LOG_ERROR("Switch: failed to attach interrupt for pin %u", pin_.getPin());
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
        enabled_ = true;
        if (!pin_.enableInterrupt()) {
            enabled_ = false;
            LOG_ERROR("Switch: failed to enable interrupt for pin %u", pin_.getPin());
        }
    }
}

void Switch::disableInterrupt() {
    if (initialized_ && enabled_) {
        pin_.disableInterrupt();
        enabled_ = false;
    }
}

void IRAM_ATTR Switch::onPinEdge(bool level, bool fromIsr, void* args) {
    Switch* self = static_cast<Switch*>(args);
    if (self == nullptr || !self->enabled_) {
        return;
    }

    Edge edge = level ? Edge::Rising : Edge::Falling;
    if (fromIsr) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xQueueSendFromISR(self->eventQueue_, &edge, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    } else {
        xQueueSend(self->eventQueue_, &edge, 0);
    }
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
                bool settledLevel = self->pin_.getLevel();
                edge = settledLevel ? Edge::Rising : Edge::Falling;
            }
            self->triggerCallback(edge);
        }
    }
}

} // namespace ESP32
} // namespace Stepper
