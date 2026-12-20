#ifndef STEPPER_MCP23017_ESP32_HPP
#define STEPPER_MCP23017_ESP32_HPP

#include <atomic>
#include <cstddef>
#include <cstdint>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "../Generic/MCP23017.hpp"

namespace Stepper {
namespace ESP32 {

/// ESP32 MCP23017 implementation backed by the ESP-IDF i2c_master driver.
class MCP23017 : public Generic::MCP23017 {
public:
    struct Config {
        i2c_master_bus_handle_t busHandle {nullptr}; // Optional borrowed bus handle; if null, created & owned
        i2c_port_num_t i2cPort {I2C_NUM_0};
        gpio_num_t sdaPin {GPIO_NUM_NC};
        gpio_num_t sclPin {GPIO_NUM_NC};
        bool enableInternalPullup {true};
        uint8_t address {DEFAULT_ADDRESS};
        uint32_t sclSpeedHz {400000};
        int xferTimeoutMs {50};
        gpio_num_t intPinA {GPIO_NUM_NC};
        gpio_num_t intPinB {GPIO_NUM_NC};
        bool mirrorInterrupts {true};
        bool intOpenDrain {true};
        bool intActiveHigh {false};
        bool intPinPullUp {true};
    };

    explicit MCP23017(const Config& config);
    ~MCP23017() override;

    MCP23017(const MCP23017&) = delete;
    MCP23017& operator=(const MCP23017&) = delete;

    bool init() override;
    void deinit();

    bool supportsPinInterrupt() const override { return hasIntPin(); }
    i2c_master_bus_handle_t getBusHandle() const { return busHandle_; }

protected:
    bool writeRegisters(uint8_t startReg, const uint8_t* data, size_t len) override;
    bool readRegisters(uint8_t startReg, uint8_t* data, size_t len) const override;

    bool hasIntPin() const {
        return config_.intPinA != GPIO_NUM_NC || config_.intPinB != GPIO_NUM_NC;
    }

    bool isAnyIntLineActive() const;
    static void IRAM_ATTR intIsrHandler(void* args);
    static void intTask(void* args);

    Config config_;
    i2c_master_bus_handle_t busHandle_ {nullptr};
    i2c_master_dev_handle_t devHandle_ {nullptr};
    bool ownsBusHandle_ {false};

    bool intActiveHighEffective_ {false};
    bool intPinAAttached_ {false};
    bool intPinBAttached_ {false};

    std::atomic<TaskHandle_t> intTaskHandle_ {nullptr};
    std::atomic<bool> stopTask_ {false};
    std::atomic<bool> taskExited_ {false};
};

} // namespace ESP32
} // namespace Stepper

#endif // STEPPER_MCP23017_ESP32_HPP
