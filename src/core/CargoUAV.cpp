#include "core/CargoUAV.h"

namespace {

// Example values for the simulation.
constexpr double batteryCapacityWh = 160.0;
constexpr double powerDrawWatts = 240.0;

} // namespace

CargoUAV::CargoUAV(const UAVSpec& spec)
    : UAV(spec, batteryCapacityWh, powerDrawWatts) {}

UAVType CargoUAV::getType() const noexcept {
    return UAVType::Cargo;
}
