#ifndef STEPPER_ENDSTOP_ESP32_HPP
#define STEPPER_ENDSTOP_ESP32_HPP

#include "Switch.hpp"
#include "../Generic/Endstop.hpp"

namespace Stepper {
namespace ESP32 {

class Endstop : public ESP32::Switch, public Generic::Endstop {
public:
    Endstop() = delete;
    explicit Endstop(Generic::Pin& pin);
    ~Endstop() override;
};

} // namespace ESP32
} // namespace Stepper

#endif // STEPPER_ENDSTOP_ESP32_HPP
