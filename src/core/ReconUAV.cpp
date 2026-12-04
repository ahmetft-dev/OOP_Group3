#include "core/ReconUAV.h"

namespace {

// Example values for the simulation.
constexpr double batteryCapacityWh = 100.0;
constexpr double powerDrawWatts = 100.0;

} // namespace

ReconUAV::ReconUAV(const UAVSpec& spec)
    : UAV(spec, batteryCapacityWh, powerDrawWatts) {}

UAVType ReconUAV::getType() const noexcept {
    return UAVType::Recon;
}
