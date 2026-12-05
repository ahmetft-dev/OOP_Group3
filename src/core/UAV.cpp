#include "core/UAV.h"
#include "io/Scenario.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace {

constexpr double secondsPerHour = 3600.0;
constexpr double twoPi = 6.28318530717958647692;
constexpr double headingTolerance = 1e-12;

struct SpeedStep {
    double distance;
    double speed;
};

struct WaypointStep {
    SpeedStep travel;
    double elapsed;
    bool arrived;
};

bool isFinitePoint(Vec2 point) {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

void validateTimeStep(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("UAV time step must be finite and positive.");
    }
}

double headingDifference(double heading, double targetHeading) {
    return std::remainder(targetHeading - heading, twoPi);
}

double turnToward(double heading, double targetHeading, double maxTurn) {
    const double difference = headingDifference(heading, targetHeading);
    if (std::abs(difference) <= maxTurn) {
        return targetHeading;
    }
    return std::remainder(heading + std::copysign(maxTurn, difference), twoPi);
}

Vec2 headingDirection(double heading) {
    return {std::cos(heading), std::sin(heading)};
}

SpeedStep advanceSpeed(double speed, double targetSpeed, double acceleration, double dt) {
    const double change = targetSpeed - speed;
    const double timeToTarget = std::abs(change) / acceleration;
    const double rampTime = std::min(dt, timeToTarget);
    const double endSpeed = dt >= timeToTarget ? targetSpeed :
        speed + std::copysign(acceleration * rampTime, change);
    return {(0.5 * speed + 0.5 * endSpeed) * rampTime + endSpeed * (dt - rampTime), endSpeed};
}

double stoppingDistance(double speed, double acceleration) {
    return (0.5 * speed) * (speed / acceleration);
}

WaypointStep advanceToWaypoint(double distance, double speed, double speedLimit,
                               double acceleration, double dt) {
    const double brakeDistance = stoppingDistance(speed, acceleration);
    if (brakeDistance >= distance) {
        // An incoming steering command can leave too little distance to brake
        // fully. Brake as much as possible and stop at the waypoint itself.
        const double arrivalTime = (distance / speed) *
            (2.0 / (1.0 + std::sqrt(1.0 - distance / brakeDistance)));
        if (dt >= arrivalTime) {
            return {{distance, 0.0}, arrivalTime, true};
        }
        return {advanceSpeed(speed, 0.0, acceleration, dt), dt, false};
    }

    // Choose the peak speed that leaves enough room to brake to zero.
    const double peakSpeed = std::min(speedLimit,
        std::hypot(speed / std::sqrt(2.0), std::sqrt(acceleration) * std::sqrt(distance)));
    const double rampTime = std::abs(peakSpeed - speed) / acceleration;
    const double rampDistance = (0.5 * speed + 0.5 * peakSpeed) * rampTime;
    const double cruiseDistance = std::max(0.0,
        distance - rampDistance - stoppingDistance(peakSpeed, acceleration));
    const double cruiseTime = cruiseDistance / peakSpeed;
    const double arrivalTime = rampTime + cruiseTime + peakSpeed / acceleration;
    if (dt >= arrivalTime) {
        return {{distance, 0.0}, arrivalTime, true};
    }

    const double rampElapsed = std::min(dt, rampTime);
    const SpeedStep ramp = advanceSpeed(speed, peakSpeed, acceleration, rampElapsed);
    const double cruiseElapsed = std::min(dt - rampElapsed, cruiseTime);
    const double brakeElapsed = dt - rampElapsed - cruiseElapsed;
    const SpeedStep brake = advanceSpeed(ramp.speed, 0.0, acceleration, brakeElapsed);
    return {{ramp.distance + ramp.speed * cruiseElapsed + brake.distance, brake.speed}, dt, false};
}

} // namespace

UAV::UAV(const UAVSpec& spec, double batteryCapacityWh, double powerDrawWatts)
    : SimEntity(spec.id, spec.position),
      battery(batteryCapacityWh, spec.batteryPct),
      powerWhPerSecond(powerDrawWatts / secondsPerHour),
      gps(spec.position),
      transceiver(spec.commRange),
      maxSpeed(spec.maxSpeed),
      maxTurnRateRadPerSec(spec.maxTurnRateRadPerSec),
      maxAcceleration(spec.maxAcceleration),
      target(spec.target) {
    if (!std::isfinite(powerDrawWatts) || powerDrawWatts < 0.0) {
        throw std::invalid_argument("UAV power draw must be finite and non-negative.");
    }
    if (!std::isfinite(maxSpeed) || maxSpeed < 0.0) {
        throw std::invalid_argument("UAV max speed must be finite and non-negative.");
    }
    if (!std::isfinite(maxTurnRateRadPerSec) || maxTurnRateRadPerSec <= 0.0 ||
        !std::isfinite(maxAcceleration) || maxAcceleration <= 0.0) {
        throw std::invalid_argument("UAV turn rate and acceleration limits must be finite and positive.");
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
    Vec2 pathVelocity = velocity;
    double pathHeading = headingRad;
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

        const Vec2 direction{offset.x / distance, offset.y / distance};
        const double targetHeading = std::atan2(direction.y, direction.x);
        const double turn = std::abs(headingDifference(pathHeading, targetHeading));
        if (turn > headingTolerance) {
            const double speed = pathVelocity.length();
            if (speed > 0.0) {
                // Brake along the current heading before turning onto the route.
                const double brakingTime = std::min(remainingTime, speed / maxAcceleration);
                const SpeedStep braking = advanceSpeed(speed, 0.0, maxAcceleration, brakingTime);
                const Vec2 nextPosition = position + pathVelocity.normalized() * braking.distance;
                if (allowsMovement && !allowsMovement(position, nextPosition)) {
                    pathVelocity = {};
                    break;
                }
                position = nextPosition;
                pathVelocity = pathVelocity.normalized() * braking.speed;
                remainingTime -= brakingTime;
                continue;
            }

            const double timeToTurn = turn / maxTurnRateRadPerSec;
            if (timeToTurn >= remainingTime) {
                pathHeading = turnToward(pathHeading, targetHeading, maxTurnRateRadPerSec * remainingTime);
                remainingTime = 0.0;
                break;
            }
            remainingTime -= timeToTurn;
        }
        pathHeading = targetHeading;

        const WaypointStep step = advanceToWaypoint(
            distance, pathVelocity.length(), maxSpeed, maxAcceleration, remainingTime);
        const Vec2 nextPosition = step.arrived ? waypoint :
            position + direction * std::min(distance, step.travel.distance);
        if (allowsMovement && !allowsMovement(position, nextPosition)) {
            pathVelocity = {};
            break;
        }

        position = nextPosition;
        pathVelocity = direction * step.travel.speed;
        remainingTime -= step.elapsed;
        if (step.arrived) {
            ++reached;
        } else {
            break;
        }
    }

    gps.update(position);
    setPosition(position);
    headingRad = pathHeading;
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

    const auto skipReachedWaypoints = [this](std::size_t index, Vec2 position) {
        while (index < plannedPath.size() && position.distanceTo(plannedPath[index]) == 0.0) {
            ++index;
        }
        return index;
    };
    const Vec2 start = getPosition();
    std::size_t reached = skipReachedWaypoints(nextWaypoint, start);
    if (!plannedPath.empty() && reached == plannedPath.size()) {
        clearPlannedPath();
        flightMode = FlightMode::Completed;
        consumeEnergyForStep(dt);
        return;
    }

    const double travelTime = poweredTime(dt);
    const double requestedSpeed = requested.length();
    const double nextHeading = requestedSpeed > 0.0 ?
        turnToward(headingRad, std::atan2(requested.y, requested.x), maxTurnRateRadPerSec * travelTime) :
        headingRad;
    const Vec2 direction = headingDirection(nextHeading);
    const double speed = velocity.length();
    SpeedStep travel = advanceSpeed(speed, requestedSpeed, maxAcceleration, travelTime);
    Vec2 end = start + direction * travel.distance;
    if (!avoidanceActive && reached < plannedPath.size() && requestedSpeed > 0.0) {
        const Vec2 waypoint = plannedPath[reached];
        const Vec2 offset = waypoint - start;
        const double distance = offset.length();
        const double waypointHeading = std::atan2(offset.y, offset.x);
        if (distance > 0.0 && std::abs(headingDifference(nextHeading, waypointHeading)) <= headingTolerance) {
            const WaypointStep step = advanceToWaypoint(
                distance, speed, requestedSpeed, maxAcceleration, travelTime);
            travel = step.travel;
            end = step.arrived ? waypoint : start + offset * std::min(1.0, travel.distance / distance);
        }
    }

    if (!allowsMovement || allowsMovement(start, end)) {
        gps.update(end);
        setPosition(end);
        velocity = direction * travel.speed;
    } else {
        velocity = {};
    }
    headingRad = nextHeading;

    nextWaypoint = skipReachedWaypoints(reached, getPosition());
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
