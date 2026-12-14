#include "core/CargoUAV.h"
#include "io/Scenario.h"

#include <cmath>
#include <stdexcept>

namespace {

// Example values for the simulation.
constexpr double batteryCapacityWh = 160.0;
constexpr double emptyPowerWatts = 240.0;
constexpr double payloadWattsPerKg = 20.0;

} // namespace

CargoUAV::CargoUAV(const UAVSpec& spec)
    : UAV(spec, batteryCapacityWh, emptyPowerWatts),
      cargo{spec.payloadWeightKg, spec.target} {
    if (!std::isfinite(cargo.payloadWeightKg) || cargo.payloadWeightKg < 0.0 ||
        !std::isfinite(currentPowerWatts())) {
        throw std::invalid_argument("Cargo payload must be non-negative and yield finite power consumption.");
    }
}

UAVType CargoUAV::getType() const noexcept {
    return UAVType::Cargo;
}

UAVSnapshot CargoUAV::getSnapshot() const {
    UAVSnapshot snapshot = UAV::getSnapshot();
    snapshot.cargo = cargo;
    return snapshot;
}

double CargoUAV::currentPowerWatts() const noexcept {
    return UAV::currentPowerWatts() + cargo.payloadWeightKg * payloadWattsPerKg;
}

void CargoUAV::onMissionTargetChanged(Vec2 target) noexcept {
    if (!cargo.delivered) {
        cargo.deliveryPoint = target;
    }
}

void CargoUAV::onMissionArrival() noexcept {
    if (cargo.payloadWeightKg > 0.0 && getPosition().distanceTo(cargo.deliveryPoint) == 0.0) {
        cargo.payloadWeightKg = 0.0;
        cargo.delivered = true;
    }
}
