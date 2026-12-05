#include "core/RelayUAV.h"

namespace {

// Example values for the simulation.
constexpr double batteryCapacityWh = 120.0;
constexpr double powerDrawWatts = 150.0;

} // namespace

RelayUAV::RelayUAV(const UAVSpec& spec)
    : UAV(spec, batteryCapacityWh, powerDrawWatts) {}

UAVType RelayUAV::getType() const noexcept {
    return UAVType::Relay;
}
