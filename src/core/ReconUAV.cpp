#include "core/ReconUAV.h"
#include "io/Scenario.h"

#include <cmath>
#include <stdexcept>

namespace {

// Example values for the simulation.
constexpr double batteryCapacityWh = 100.0;
constexpr double powerDrawWatts = 100.0;
constexpr double sensorPowerWatts = 40.0;

} // namespace

ReconUAV::ReconUAV(const UAVSpec& spec)
    : UAV(spec, batteryCapacityWh, powerDrawWatts),
      patrolWaypoints(spec.patrolWaypoints),
      recon{spec.sensorDuty, std::nullopt} {
    if (!std::isfinite(recon.sensorDuty) || recon.sensorDuty < 0.0 || recon.sensorDuty > 1.0) {
        throw std::invalid_argument("Recon sensor duty must be between zero and one.");
    }
    for (const Vec2 waypoint : patrolWaypoints) {
        if (!std::isfinite(waypoint.x) || !std::isfinite(waypoint.y)) {
            throw std::invalid_argument("Recon patrol waypoints must have finite coordinates.");
        }
    }
    if (!patrolWaypoints.empty()) {
        setTarget(patrolWaypoints.front());
        recon.patrolWaypointIndex = 0;
    }
}

UAVType ReconUAV::getType() const noexcept {
    return UAVType::Recon;
}

UAVSnapshot ReconUAV::getSnapshot() const {
    UAVSnapshot snapshot = UAV::getSnapshot();
    snapshot.recon = recon;
    if (hasReturnOrder() || snapshot.flightMode == FlightMode::Emergency) {
        snapshot.recon->patrolWaypointIndex.reset();
    }
    return snapshot;
}

double ReconUAV::currentPowerWatts() const noexcept {
    return UAV::currentPowerWatts() + sensorPowerWatts * recon.sensorDuty;
}

void ReconUAV::onMissionTargetChanged(Vec2) noexcept {
    recon.patrolWaypointIndex.reset();
}

std::optional<Vec2> ReconUAV::selectNextMissionTarget() noexcept {
    if (!recon.patrolWaypointIndex) {
        return std::nullopt;
    }
    const std::size_t current = *recon.patrolWaypointIndex;
    const Vec2 position = getPosition();
    if (position.distanceTo(patrolWaypoints[current]) != 0.0) {
        return std::nullopt;
    }

    std::size_t next = (current + 1) % patrolWaypoints.size();
    while (next != current) {
        if (position.distanceTo(patrolWaypoints[next]) != 0.0) {
            recon.patrolWaypointIndex = next;
            return patrolWaypoints[next];
        }
        next = (next + 1) % patrolWaypoints.size();
    }
    return std::nullopt;
}
