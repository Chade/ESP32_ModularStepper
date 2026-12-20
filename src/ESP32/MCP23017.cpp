#include "MCP23017.hpp"

#include <cstring>

#include "../Generic/Log.hpp"

namespace Stepper {
namespace ESP32 {

MCP23017::MCP23017(const Config& config)
        : Generic::MCP23017(config.address,
                            config.mirrorInterrupts,
                            config.intOpenDrain,
                            config.intActiveHigh),
          config_(config),
          intActiveHighEffective_(config.intOpenDrain ? false : config.intActiveHigh) {
}

MCP23017::~MCP23017() {
    deinit();
}

bool MCP23017::init() {
    if (initialized_ && devHandle_ != nullptr) {
        return true;
    }

    if (address_ < MIN_ADDRESS || address_ > MAX_ADDRESS) {
        LOG_ERROR("MCP23017: invalid I2C address 0x%02X (expected 0x%02X..0x%02X)",
                  address_, MIN_ADDRESS, MAX_ADDRESS);
        return false;
    }

    if (config_.busHandle == nullptr &&
        (config_.sdaPin == GPIO_NUM_NC || config_.sclPin == GPIO_NUM_NC)) {
        LOG_ERROR("MCP23017: provide either busHandle or valid sdaPin/sclPin");
        return false;
    }

    if (config_.busHandle != nullptr) {
        busHandle_ = config_.busHandle;
        ownsBusHandle_ = false;
    } else {
        i2c_master_bus_config_t busCfg = {};
        busCfg.i2c_port = config_.i2cPort;
        busCfg.sda_io_num = config_.sdaPin;
        busCfg.scl_io_num = config_.sclPin;
        busCfg.clk_source = I2C_CLK_SRC_DEFAULT;
        busCfg.glitch_ignore_cnt = 7;
        busCfg.flags.enable_internal_pullup = config_.enableInternalPullup ? 1U : 0U;

        esp_err_t err = i2c_new_master_bus(&busCfg, &busHandle_);
        if (err != ESP_OK || busHandle_ == nullptr) {
            LOG_ERROR("MCP23017: i2c_new_master_bus failed (%d)", static_cast<int>(err));
            busHandle_ = nullptr;
            return false;
        }
        ownsBusHandle_ = true;
    }

    i2c_device_config_t devCfg = {};
    devCfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    devCfg.device_address = config_.address;
    devCfg.scl_speed_hz = config_.sclSpeedHz;

    esp_err_t err = i2c_master_bus_add_device(busHandle_, &devCfg, &devHandle_);
    if (err != ESP_OK || devHandle_ == nullptr) {
        LOG_ERROR("MCP23017 (0x%02X): i2c_master_bus_add_device failed (%d)",
                  address_, static_cast<int>(err));
        deinit();
        return false;
    }

    if (!Generic::MCP23017::init()) {
        deinit();
        return false;
    }

    if (hasIntPin()) {
        intActiveHighEffective_ = config_.intOpenDrain ? false : config_.intActiveHigh;
        const gpio_int_type_t intrType = intActiveHighEffective_ ? GPIO_INTR_POSEDGE : GPIO_INTR_NEGEDGE;

        auto configureIntPin = [this, intrType](gpio_num_t pin) -> bool {
            if (pin == GPIO_NUM_NC) {
                return true;
            }
            gpio_config_t ioCfg = {};
            ioCfg.pin_bit_mask = 1ULL << static_cast<uint64_t>(pin);
            ioCfg.mode = GPIO_MODE_INPUT;
            ioCfg.pull_up_en = config_.intPinPullUp ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
            ioCfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
            ioCfg.intr_type = intrType;
            esp_err_t cfgErr = gpio_config(&ioCfg);
            if (cfgErr != ESP_OK) {
                LOG_ERROR("MCP23017: gpio_config failed for INT GPIO %d (%d)",
                          static_cast<int>(pin), static_cast<int>(cfgErr));
                return false;
            }
            return true;
        };

        if (!configureIntPin(config_.intPinA) || !configureIntPin(config_.intPinB)) {
            deinit();
            return false;
        }

        stopTask_.store(false, std::memory_order_release);
        taskExited_.store(false, std::memory_order_release);

        TaskHandle_t createdTask = nullptr;
        BaseType_t taskCreated = xTaskCreatePinnedToCore(
            MCP23017::intTask,
            "Mcp23017IntTask",
            4096,
            this,
            configMAX_PRIORITIES - 2,
            &createdTask,
            1
        );
        if (taskCreated != pdPASS || createdTask == nullptr) {
            LOG_ERROR("MCP23017 (0x%02X): failed to create interrupt task", address_);
            deinit();
            return false;
        }
        intTaskHandle_.store(createdTask, std::memory_order_release);

        static bool isrServiceInstalled = false;
        if (!isrServiceInstalled) {
            err = gpio_install_isr_service(0);
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
                LOG_ERROR("MCP23017: gpio_install_isr_service failed (%d)", static_cast<int>(err));
                deinit();
                return false;
            }
            isrServiceInstalled = true;
        }

        if (config_.intPinA != GPIO_NUM_NC) {
            err = gpio_isr_handler_add(config_.intPinA, MCP23017::intIsrHandler, this);
            if (err != ESP_OK) {
                LOG_ERROR("MCP23017: gpio_isr_handler_add failed for INT A GPIO %d (%d)",
                          static_cast<int>(config_.intPinA), static_cast<int>(err));
                deinit();
                return false;
            }
            intPinAAttached_ = true;
            gpio_intr_enable(config_.intPinA);
        }

        if (config_.intPinB != GPIO_NUM_NC && config_.intPinB != config_.intPinA) {
            err = gpio_isr_handler_add(config_.intPinB, MCP23017::intIsrHandler, this);
            if (err != ESP_OK) {
                LOG_ERROR("MCP23017: gpio_isr_handler_add failed for INT B GPIO %d (%d)",
                          static_cast<int>(config_.intPinB), static_cast<int>(err));
                deinit();
                return false;
            }
            intPinBAttached_ = true;
            gpio_intr_enable(config_.intPinB);
        }

        if (isAnyIntLineActive()) {
            xTaskNotifyGive(createdTask);
        }
    }

    return true;
}

void MCP23017::deinit() {
    if (intPinAAttached_) {
        gpio_intr_disable(config_.intPinA);
        gpio_isr_handler_remove(config_.intPinA);
        intPinAAttached_ = false;
    }
    if (intPinBAttached_) {
        gpio_intr_disable(config_.intPinB);
        gpio_isr_handler_remove(config_.intPinB);
        intPinBAttached_ = false;
    }

    TaskHandle_t handle = intTaskHandle_.exchange(nullptr, std::memory_order_acq_rel);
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

    {
        std::lock_guard<std::mutex> lock(mutex_);
        initialized_ = false;
    }

    if (devHandle_ != nullptr) {
        i2c_master_bus_rm_device(devHandle_);
        devHandle_ = nullptr;
    }

    if (ownsBusHandle_ && busHandle_ != nullptr) {
        i2c_del_master_bus(busHandle_);
        busHandle_ = nullptr;
        ownsBusHandle_ = false;
    } else if (!ownsBusHandle_) {
        busHandle_ = nullptr;
    }
}

bool MCP23017::isAnyIntLineActive() const {
    if (config_.intPinA != GPIO_NUM_NC) {
        const bool levelA = (gpio_get_level(config_.intPinA) != 0);
        if (levelA == intActiveHighEffective_) {
            return true;
        }
    }
    if (config_.intPinB != GPIO_NUM_NC) {
        const bool levelB = (gpio_get_level(config_.intPinB) != 0);
        if (levelB == intActiveHighEffective_) {
            return true;
        }
    }
    return false;
}

bool MCP23017::writeRegisters(uint8_t startReg, const uint8_t* data, size_t len) {
    if (devHandle_ == nullptr || (data == nullptr && len > 0)) {
        return false;
    }
    if (len > 23) {
        LOG_ERROR("MCP23017 (0x%02X): writeRegisters length %u exceeds buffer limit",
                  address_, static_cast<unsigned>(len));
        return false;
    }

    uint8_t buf[24];
    buf[0] = startReg;
    if (len > 0) {
        memcpy(&buf[1], data, len);
    }

    esp_err_t err = i2c_master_transmit(devHandle_, buf, len + 1, config_.xferTimeoutMs);
    if (err != ESP_OK) {
        LOG_ERROR("MCP23017 (0x%02X): I2C write reg 0x%02X failed (%d)",
                  address_, startReg, static_cast<int>(err));
        return false;
    }
    return true;
}

bool MCP23017::readRegisters(uint8_t startReg, uint8_t* data, size_t len) const {
    if (devHandle_ == nullptr || data == nullptr || len == 0) {
        return false;
    }

    esp_err_t err = i2c_master_transmit_receive(devHandle_, &startReg, 1, data, len, config_.xferTimeoutMs);
    if (err != ESP_OK) {
        LOG_ERROR("MCP23017 (0x%02X): I2C read reg 0x%02X failed (%d)",
                  address_, startReg, static_cast<int>(err));
        return false;
    }
    return true;
}

void IRAM_ATTR MCP23017::intIsrHandler(void* args) {
    MCP23017* self = static_cast<MCP23017*>(args);
    if (self == nullptr) {
        return;
    }
    TaskHandle_t task = self->intTaskHandle_.load(std::memory_order_acquire);
    if (task != nullptr) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(task, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void MCP23017::intTask(void* args) {
    MCP23017* self = static_cast<MCP23017*>(args);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (self->stopTask_.load(std::memory_order_acquire)) {
            break;
        }
        for (int pass = 0; pass < 8; ++pass) {
            self->handleInterrupt();
            if (!self->isAnyIntLineActive() || self->stopTask_.load(std::memory_order_acquire)) {
                break;
            }
        }
    }
    self->taskExited_.store(true, std::memory_order_release);
    vTaskDelete(nullptr);
}

} // namespace ESP32
} // namespace Stepper
