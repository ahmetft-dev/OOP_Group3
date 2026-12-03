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

void validateTimeStep(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("UAV time step must be finite and positive.");
    }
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
    validateTimeStep(dt);
    const Vec2 nextPosition = getPosition() + velocity * poweredTime(dt);
    // GPS rejects non-finite coordinates before the entity position is changed.
    gps.update(nextPosition);
    setPosition(nextPosition);
    consumeEnergyForStep(dt);
}

void UAV::updateAlongPath(double dt, const MovementCheck& allowsMovement) {
    validateTimeStep(dt);
    if (flightMode == FlightMode::Evading) {
        flightMode = plannedPath.empty() ? FlightMode::Idle : FlightMode::FollowingRoute;
    }
    if (plannedPath.empty()) {
        velocity = {};
        update(dt);
        return;
    }

    Vec2 position = getPosition();
    Vec2 pathVelocity;
    const double poweredSeconds = poweredTime(dt);
    double remainingTime = poweredSeconds;
    std::size_t reached = nextWaypoint;

    while (reached < plannedPath.size()) {
        const Vec2 waypoint = plannedPath[reached];
        const Vec2 offset = waypoint - position;
        const double distance = offset.length();
        if (distance == 0.0) {
            ++reached;
            continue;
        }
        if (remainingTime == 0.0 || maxSpeed == 0.0) {
            break;
        }

        const double timeToWaypoint = distance / maxSpeed;
        const Vec2 direction{offset.x / distance, offset.y / distance};
        const bool reachesWaypoint = timeToWaypoint <= remainingTime;
        const Vec2 nextPosition = reachesWaypoint ? waypoint :
            position + offset * std::min(1.0, (maxSpeed * remainingTime) / distance);
        if (allowsMovement && !allowsMovement(position, nextPosition)) {
            pathVelocity = {};
            break;
        }

        position = nextPosition;
        pathVelocity = direction * (maxSpeed / std::max(1.0, direction.length()));
        if (reachesWaypoint) {
            remainingTime -= timeToWaypoint;
            ++reached;
        } else {
            break;
        }
    }

    gps.update(position);
    setPosition(position);
    if (pathVelocity.x != 0.0 || pathVelocity.y != 0.0) {
        headingRad = std::atan2(pathVelocity.y, pathVelocity.x);
    }
    const bool returnedHome = reached == plannedPath.size() && flightMode == FlightMode::ReturningHome;
    if (reached == plannedPath.size()) {
        clearPlannedPath();
        flightMode = FlightMode::Completed;
    } else {
        nextWaypoint = reached;
        velocity = pathVelocity;
    }
    consumeEnergyForStep(returnedHome ? poweredSeconds - remainingTime : dt);
    if (returnedHome) {
        flightMode = FlightMode::Completed;
    }
}

void UAV::updateWithSteering(double dt, Vec2 desiredVelocity, bool avoidanceActive, const MovementCheck& allowsMovement) {
    validateTimeStep(dt);
    const Vec2 requested = limitVelocity(desiredVelocity);
    if (battery.isEmpty()) {
        consumeEnergyForStep(dt);
        return;
    }

    const Vec2 start = getPosition();
    const double travelTime = poweredTime(dt);
    Vec2 end = start + requested * travelTime;
    const double speed = requested.length();
    if (!avoidanceActive && nextWaypoint < plannedPath.size() && speed > 0.0) {
        const Vec2 waypoint = plannedPath[nextWaypoint];
        const double timeToWaypoint = start.distanceTo(waypoint) / speed;
        if (timeToWaypoint <= travelTime &&
            (start + requested * timeToWaypoint).distanceTo(waypoint) <= 1e-9) {
            end = waypoint;
        }
    }

    if (allowsMovement(start, end)) {
        gps.update(end);
        setPosition(end);
        if (start.x != end.x || start.y != end.y) {
            velocity = requested;
            headingRad = std::atan2(velocity.y, velocity.x);
        } else {
            velocity = {};
        }
    } else {
        velocity = {};
    }

    while (nextWaypoint < plannedPath.size() && getPosition().distanceTo(plannedPath[nextWaypoint]) == 0.0) {
        ++nextWaypoint;
    }
    if (!plannedPath.empty() && nextWaypoint == plannedPath.size()) {
        clearPlannedPath();
        flightMode = FlightMode::Completed;
    } else if (avoidanceActive) {
        flightMode = FlightMode::Evading;
    } else {
        flightMode = plannedPath.empty() ? FlightMode::Idle : FlightMode::FollowingRoute;
    }
    consumeEnergyForStep(dt);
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
    snapshot.plannedPath.assign(plannedPath.begin() + nextWaypoint, plannedPath.end());
    snapshot.velocity = velocity;
    snapshot.target = target;
    snapshot.maxSpeed = maxSpeed;
    snapshot.commRange = transceiver.getRange();
    return snapshot;
}

Vec2 UAV::getGpsPosition() const {
    return gps.getReportedPosition();
}

Vec2 UAV::getTarget() const noexcept {
    return target;
}

FlightMode UAV::getFlightMode() const noexcept {
    return flightMode;
}

bool UAV::needsBatteryReturn() const {
    return !battery.isEmpty() && battery.isLow();
}

Vec2 UAV::limitVelocity(Vec2 desiredVelocity) const {
    const double speed = desiredVelocity.length();
    if (!std::isfinite(speed)) {
        throw std::invalid_argument("UAV velocity must have a finite magnitude.");
    }
    if (speed > maxSpeed) {
        const Vec2 direction{desiredVelocity.x / speed, desiredVelocity.y / speed};
        return direction * (maxSpeed / std::max(1.0, direction.length()));
    }
    return desiredVelocity;
}

void UAV::setVelocity(Vec2 newVelocity) {
    const Vec2 limited = limitVelocity(newVelocity);
    if (battery.isEmpty()) {
        return;
    }
    velocity = limited;
    if (velocity.x != 0.0 || velocity.y != 0.0) {
        headingRad = std::atan2(velocity.y, velocity.x);
    }
}

void UAV::setTarget(Vec2 newTarget) {
    if (!isFinitePoint(newTarget)) {
        throw std::invalid_argument("UAV target must have finite coordinates.");
    }
    if (target.x != newTarget.x || target.y != newTarget.y) {
        clearPlannedPath();
        target = newTarget;
        if (flightMode == FlightMode::Completed) {
            flightMode = FlightMode::Idle;
        }
    }
}

void UAV::setPlannedPath(std::vector<Vec2> remainingWaypoints, FlightMode routeMode) {
    Vec2 previous = getPosition();
    for (const Vec2 waypoint : remainingWaypoints) {
        if (!isFinitePoint(waypoint) || !std::isfinite(previous.distanceTo(waypoint))) {
            throw std::invalid_argument("UAV paths must have finite waypoints and segment lengths.");
        }
        previous = waypoint;
    }
    plannedPath = std::move(remainingWaypoints);
    nextWaypoint = 0;
    velocity = {};
    if (battery.isEmpty()) {
        flightMode = FlightMode::Emergency;
    } else {
        flightMode = plannedPath.empty() ? FlightMode::Completed : routeMode;
    }
}

void UAV::clearPlannedPath() noexcept {
    if (!plannedPath.empty()) {
        plannedPath.clear();
        nextWaypoint = 0;
        velocity = {};
    }
    if (flightMode == FlightMode::FollowingRoute) {
        flightMode = FlightMode::Idle;
    }
}

void UAV::setFlightMode(FlightMode newMode) noexcept {
    flightMode = newMode;
}

void UAV::setCommStatus(CommStatus newStatus) noexcept {
    commStatus = newStatus;
}

double UAV::poweredTime(double dt) const noexcept {
    if (battery.isEmpty()) {
        return 0.0;
    }
    if (powerWhPerSecond == 0.0) {
        return dt;
    }
    return std::min(dt, battery.remainingEnergyWh() / powerWhPerSecond);
}

void UAV::consumeEnergyForStep(double dt) {
    consumeEnergyWh(std::min(powerWhPerSecond * dt, battery.remainingEnergyWh()));
}

void UAV::consumeEnergyWh(double amount) {
    battery.consumeWh(amount);
    if (battery.isEmpty()) {
        velocity = {};
        flightMode = FlightMode::Emergency;
    }
}
