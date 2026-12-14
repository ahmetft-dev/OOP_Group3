#include "core/RelayUAV.h"

namespace {

// Example values for the simulation.
constexpr double batteryCapacityWh = 120.0;
constexpr double powerDrawWatts = 150.0;
constexpr double relayPowerWatts = 50.0;

} // namespace

RelayUAV::RelayUAV(const UAVSpec& spec)
    : UAV(spec, batteryCapacityWh, powerDrawWatts) {}

UAVType RelayUAV::getType() const noexcept {
    return UAVType::Relay;
}

void RelayUAV::setRelayAssignmentActive(bool active) noexcept {
    relayAssignmentActive = active;
}

double RelayUAV::currentPowerWatts() const noexcept {
    return UAV::currentPowerWatts() + (relayAssignmentActive ? relayPowerWatts : 0.0);
}
