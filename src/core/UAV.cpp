#include "core/UAV.h"
#include "io/Scenario.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace {

constexpr double secondsPerHour = 3600.0;

bool isFinitePoint(Vec2 point) {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

} // namespace

UAV::UAV(const UAVSpec& spec, double batteryCapacityWh, double powerDrawWatts)
    : SimEntity(spec.id, spec.position),
      battery(batteryCapacityWh, spec.batteryPct),
      powerWhPerSecond(powerDrawWatts / secondsPerHour),
      gps(spec.position),
      transceiver(spec.commRange),
      maxSpeed(spec.maxSpeed),
      target(spec.target) {
    if (!std::isfinite(powerDrawWatts) || powerDrawWatts < 0.0) {
        throw std::invalid_argument("UAV power draw must be finite and non-negative.");
    }
    if (!std::isfinite(maxSpeed) || maxSpeed < 0.0) {
        throw std::invalid_argument("UAV max speed must be finite and non-negative.");
    }
    if (!isFinitePoint(target)) {
        throw std::invalid_argument("UAV target must have finite coordinates.");
    }
}

void UAV::update(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("UAV time step must be finite and positive.");
    }

    const double availableWh = battery.remainingEnergyWh();
    const double requestedWh = powerWhPerSecond * dt;

    double poweredTime = dt;
    if (battery.isEmpty()) {
        poweredTime = 0.0;
    } else if (requestedWh >= availableWh) {
        poweredTime = std::min(dt, availableWh / powerWhPerSecond);
    }

    const Vec2 nextPosition = getPosition() + velocity * poweredTime;
    // GPS rejects non-finite coordinates before the entity position is changed.
    gps.update(nextPosition);
    setPosition(nextPosition);
    consumeEnergyWh(std::min(requestedWh, availableWh));
}

UAVSnapshot UAV::getSnapshot() const {
    UAVSnapshot snapshot;
    snapshot.id = getId();
    snapshot.type = getType();
    snapshot.position = getPosition();
    snapshot.headingRad = headingRad;
    snapshot.speed = velocity.length();
    snapshot.batteryPct = battery.percentage();
    snapshot.flightMode = flightMode;
    snapshot.commStatus = commStatus;
    snapshot.plannedPath = plannedPath;
    snapshot.velocity = velocity;
    snapshot.target = target;
    snapshot.maxSpeed = maxSpeed;
    snapshot.commRange = transceiver.getRange();
    return snapshot;
}

Vec2 UAV::getGpsPosition() const {
    return gps.getReportedPosition();
}

void UAV::setVelocity(Vec2 newVelocity) {
    const double speed = newVelocity.length();
    if (!std::isfinite(speed)) {
        throw std::invalid_argument("UAV velocity must have a finite magnitude.");
    }
    if (battery.isEmpty()) {
        return;
    }

    velocity = newVelocity;
    if (speed > maxSpeed) {
        const Vec2 direction{newVelocity.x / speed, newVelocity.y / speed};
        velocity = direction * maxSpeed;
    }
    if (velocity.x != 0.0 || velocity.y != 0.0) {
        headingRad = std::atan2(velocity.y, velocity.x);
    }
}

void UAV::setTarget(Vec2 newTarget) {
    if (!isFinitePoint(newTarget)) {
        throw std::invalid_argument("UAV target must have finite coordinates.");
    }
    if (target.x != newTarget.x || target.y != newTarget.y) {
        plannedPath.clear();
        target = newTarget;
    }
}

void UAV::setPlannedPath(std::vector<Vec2> remainingWaypoints) {
    for (const Vec2 waypoint : remainingWaypoints) {
        if (!isFinitePoint(waypoint)) {
            throw std::invalid_argument("UAV waypoints must have finite coordinates.");
        }
    }
    plannedPath = std::move(remainingWaypoints);
}

void UAV::setFlightMode(FlightMode newMode) noexcept {
    flightMode = newMode;
}

void UAV::setCommStatus(CommStatus newStatus) noexcept {
    commStatus = newStatus;
}

void UAV::consumeEnergyWh(double amount) {
    battery.consumeWh(amount);
    if (battery.isEmpty()) {
        velocity = {};
        flightMode = FlightMode::Emergency;
    }
}
