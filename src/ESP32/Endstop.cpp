#include "Endstop.hpp"

namespace Stepper {
namespace ESP32 {

Endstop::Endstop(Generic::Pin& pin)
        : Generic::Switch(pin), ESP32::Switch(pin), Generic::Endstop(pin) {
}

Endstop::~Endstop() = default;

} // namespace ESP32
} // namespace Stepper
