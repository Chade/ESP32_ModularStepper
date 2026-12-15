#ifndef STEPPER_DRIVER_ESP32_MCPWM_HPP
#define STEPPER_DRIVER_ESP32_MCPWM_HPP

#include <driver/mcpwm_prelude.h>
#include <driver/mcpwm_types.h>

#include "Driver.hpp"
#include "../Generic/Pin.hpp"


namespace Stepper {
namespace ESP32 {
namespace MCPWM {
    class Driver : public ESP32::Driver {
    public:
        Driver() = delete;
        Driver(Generic::Pin* enablePin, Generic::Pin& stepPin, Generic::Pin& directionPin, uint8_t microsteps = 1, int groupId = -1);
        Driver(Generic::Pin& enablePin, Generic::Pin& stepPin, Generic::Pin& directionPin, uint8_t microsteps = 1, int groupId = -1);
        ~Driver() override;

        bool init() override;
        void start() override;
        void stop() override;
        bool isRunning() override;
        void startOnce();
        void startSync();

        int getGroupId() const { return activeGroupId_; }

    private:
        void deinit();
        inline uint32_t timerTicksFromUs(float timeUs) {
            constexpr uint8_t scaleFixed = 12;
            uint32_t timeFixed = static_cast<uint32_t>(timeUs * (1 << scaleFixed));  
            return (timeFixed >> (scaleFixed - timerScaleShift_ + timerBaseShift_));
        };

        inline uint32_t timerTicksToUs(uint32_t ticks) {
            if (timerScaleShift_ > timerBaseShift_)
                return ticks >> (timerScaleShift_ - timerBaseShift_);
            return ticks << (timerBaseShift_ - timerScaleShift_);
        };

        // Update function will be called periodically from the underlying task
        // with the number of steps done since last update and the new pulse period to apply.
        void update(uint32_t stepsDone, uint32_t stepsToDo, float pulsePeriodNew_us, float pulsePeriodIncrement_us) override;

        static bool IRAM_ATTR comperatorCallbackOnReach(mcpwm_cmpr_handle_t comparator, const mcpwm_compare_event_data_t* edata, void* user_ctx);
        static bool IRAM_ATTR stepTimerCallbackOnFull(mcpwm_timer_handle_t timer, const mcpwm_timer_event_data_t* edata, void* user_ctx);
        static bool IRAM_ATTR stepTimerCallbackOnEmpty(mcpwm_timer_handle_t timer, const mcpwm_timer_event_data_t* edata, void* user_ctx);
        static bool IRAM_ATTR stepTimerCallbackOnStop(mcpwm_timer_handle_t timer, const mcpwm_timer_event_data_t* edata, void* user_ctx);

        const uint8_t timerBaseShift_ = 2;
        const uint32_t timerBaseResolution_ = 250'000;
        const uint8_t timerScaleShift_;
        const uint32_t timerResolutionHz_;
        const int stepLevelDisabled_;
        
        int requestedGroupId_ {-1};
        int activeGroupId_ {-1};
        bool timerEnabled_ {false};
        bool mcpwmTimerRunning_ {false};

        mcpwm_timer_handle_t stepTimerHandle_ {nullptr};
        mcpwm_oper_handle_t  operatorHandle_ {nullptr};
        mcpwm_cmpr_handle_t  comparatorHandle_ {nullptr};
        mcpwm_gen_handle_t   generatorHandle_ {nullptr};
    };
} // namespace MCPWM
} // namespace ESP32
} // namespace Stepper

#endif //STEPPER_DRIVER_ESP32_MCPWM_HPP