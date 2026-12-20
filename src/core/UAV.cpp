#include "core/UAV.h"
#include "core/FlightBehavior.h"
#include "io/Scenario.h"
#include "navigation/NavigationTypes.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {

constexpr double secondsPerHour = 3600.0;
constexpr double returnReserveRatio = 0.20;
constexpr double twoPi = 6.28318530717958647692;
constexpr double headingTolerance = 1e-12;
constexpr double maxTurnSegmentAngle = 0.1;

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
                               double acceleration, double dt, double arrivalSpeed = 0.0) {
    const double brakeDistance = (0.5 * speed + 0.5 * arrivalSpeed) *
        (std::max(0.0, speed - arrivalSpeed) / acceleration);
    if (brakeDistance >= distance) {
        // An incoming steering command can leave too little distance to brake
        // fully. Brake as much as possible and stop at the waypoint itself.
        const double arrivalTime = (distance / speed) *
            (2.0 / (1.0 + std::sqrt(1.0 - distance / stoppingDistance(speed, acceleration))));
        if (dt >= arrivalTime) {
            return {{distance, arrivalSpeed}, arrivalTime, true};
        }
        return {advanceSpeed(speed, arrivalSpeed, acceleration, dt), dt, false};
    }

    // Accelerate only as far as the remaining distance allows before braking.
    const double peakSpeed = std::min(speedLimit,
        std::max(arrivalSpeed, std::hypot(std::hypot(speed, arrivalSpeed) / std::sqrt(2.0),
                                          std::sqrt(acceleration) * std::sqrt(distance))));
    const double rampTime = std::abs(peakSpeed - speed) / acceleration;
    const double rampDistance = (0.5 * speed + 0.5 * peakSpeed) * rampTime;
    const double brakeTime = (peakSpeed - arrivalSpeed) / acceleration;
    const double cruiseDistance = std::max(0.0, distance - rampDistance -
        (0.5 * peakSpeed + 0.5 * arrivalSpeed) * brakeTime);
    const double cruiseTime = cruiseDistance / peakSpeed;
    const double arrivalTime = rampTime + cruiseTime + brakeTime;
    if (dt >= arrivalTime) {
        return {{distance, arrivalSpeed}, arrivalTime, true};
    }

    const double rampElapsed = std::min(dt, rampTime);
    const SpeedStep ramp = advanceSpeed(speed, peakSpeed, acceleration, rampElapsed);
    const double cruiseElapsed = std::min(dt - rampElapsed, cruiseTime);
    const double brakeElapsed = dt - rampElapsed - cruiseElapsed;
    const SpeedStep brake = advanceSpeed(ramp.speed, arrivalSpeed, acceleration, brakeElapsed);
    return {{ramp.distance + ramp.speed * cruiseElapsed + brake.distance, brake.speed}, dt, false};
}

const FlightBehavior& selectFlightBehavior(bool returningHome, const SteeringCommand* steering) {
    static const PatrolBehavior patrol;
    static const EvadeBehavior evade;
    static const ReturnToBaseBehavior returnToBase;
    if (returningHome) {
        return returnToBase;
    }
    if (steering && steering->avoidanceActive) {
        return evade;
    }
    return patrol;
}

} // namespace

UAV::UAV(const UAVSpec& spec, double batteryCapacityWh, double powerDrawWatts)
    : SimEntity(spec.id, spec.position),
      battery(batteryCapacityWh, spec.batteryPct),
      basePowerWatts(powerDrawWatts),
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
    if (battery.isEmpty()) {
        flightState.depleteBattery();
    }
}

void UAV::update(double dt) {
    validateTimeStep(dt);
    if (flightState.isStopped()) {
        return;
    }
    const Vec2 nextPosition = getPosition() + velocity * poweredTime(dt);
    // GPS rejects non-finite coordinates before the entity position is changed.
    gps.update(nextPosition);
    setPosition(nextPosition);
    consumeEnergyForStep(dt);
}

void UAV::stepFlight(double dt, const SteeringCommand* steering, const MovementCheck& allowsMovement) {
    const bool returningHome = flightState.hasReturnOrder();
    const SteeringCommand* request = returningHome || flightState.acceptsSteering() ? steering : nullptr;
    const FlightBehavior& behavior = selectFlightBehavior(returningHome, request);
    const FlightMotion motion = behavior.computeDesiredMotion(request);
    if (motion.kind == FlightMotionKind::FollowRoute) {
        updateAlongPath(dt, allowsMovement);
    } else {
        updateWithSteering(dt, motion.desiredVelocity, motion.kind == FlightMotionKind::Evade, allowsMovement);
    }
}

bool UAV::advanceMission() noexcept {
    if (flightState.mode() != FlightMode::Completed || hasReturnOrder()) {
        return false;
    }
    const auto next = selectNextMissionTarget();
    if (!next) {
        return false;
    }
    changeMissionTarget(*next);
    return true;
}

Vec2 UAV::RouteTurn::pointAt(double angle) const noexcept {
    const Vec2 along = headingDirection(entryHeading);
    const Vec2 normal{-along.y, along.x};
    const double halfSine = std::sin(angle / 2.0);
    return entry + along * (radius * std::sin(angle)) +
        normal * (std::copysign(radius, sweep) * (2.0 * halfSine * halfSine));
}

std::optional<UAV::RouteTurn> UAV::planTurn(Vec2 position, Vec2 waypoint, Vec2 next,
                                            double speed, const MovementCheck& allowsMovement) const {
    const Vec2 inbound = waypoint - position;
    const Vec2 outbound = next - waypoint;
    const double incomingLength = inbound.length();
    const double outgoingLength = outbound.length();
    const double heading = std::atan2(inbound.y, inbound.x);
    const double sweep = headingDifference(heading, std::atan2(outbound.y, outbound.x));
    const double angle = std::abs(sweep);
    if (outgoingLength == 0.0 || angle <= 1e-4 || angle >= twoPi / 2.0 - 1e-4) {
        return std::nullopt;
    }

    // Keep room on both legs for adjacent turns and for braking at the goal.
    const double trim = 0.25 * std::min(incomingLength, outgoingLength);
    const Vec2 entry = waypoint - inbound.normalized() * trim;
    const Vec2 exit = waypoint + outbound.normalized() * trim;
    const double radius = trim / std::tan(angle / 2.0);
    const double approachLength = position.distanceTo(entry);
    const double turnSpeed = std::min({maxSpeed, radius * maxTurnRateRadPerSec,
        std::sqrt(maxAcceleration) * std::sqrt(radius),
        std::sqrt(maxAcceleration) * std::sqrt(2.0) * std::sqrt(approachLength)});
    if (turnSpeed <= 0.0 || !std::isfinite(radius) || radius <= 0.0 ||
        turnSpeed / radius == 0.0 ||
        entry.distanceTo(waypoint) == 0.0 || exit.distanceTo(waypoint) == 0.0 ||
        stoppingDistance(speed, maxAcceleration) - stoppingDistance(turnSpeed, maxAcceleration) > approachLength) {
        return std::nullopt;
    }

    RouteTurn turn{entry, exit, heading, sweep, radius, turnSpeed};
    if (allowsMovement) {
        Vec2 previous = entry;
        for (double offset = maxTurnSegmentAngle; offset < angle; offset += maxTurnSegmentAngle) {
            const Vec2 point = turn.pointAt(offset);
            if (!allowsMovement(previous, point)) {
                return std::nullopt;
            }
            previous = point;
        }
        if (!allowsMovement(previous, exit)) {
            return std::nullopt;
        }
    }
    return turn;
}

void UAV::updateAlongPath(double dt, const MovementCheck& allowsMovement) {
    validateTimeStep(dt);
    if (flightState.isStopped()) {
        return;
    }
    flightState.resumeRoute(!plannedPath.empty());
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
        if (routeTurn && routeTurn->entered) {
            if (remainingTime == 0.0) {
                break;
            }
            auto& turn = *routeTurn;
            const double totalAngle = std::abs(turn.sweep);
            const double remainingAngle = totalAngle - turn.progress;
            const double rate = turn.speed / turn.radius;
            const double angleStep = std::min(remainingAngle, maxTurnSegmentAngle);
            const double elapsed = std::min(remainingTime, angleStep / rate);
            const bool finished = remainingAngle / rate <= elapsed;
            turn.progress = finished ? totalAngle : std::min(totalAngle, turn.progress + elapsed * rate);
            const Vec2 nextPosition = finished ? turn.exit : turn.pointAt(turn.progress);
            if (allowsMovement && !allowsMovement(position, nextPosition)) {
                pathVelocity = {};
                routeTurn.reset();
                break;
            }
            position = nextPosition;
            pathHeading = std::remainder(turn.entryHeading + std::copysign(turn.progress, turn.sweep), twoPi);
            pathVelocity = headingDirection(pathHeading) * turn.speed;
            remainingTime -= elapsed;
            if (finished) {
                ++reached;
                routeTurn.reset();
            }
            continue;
        }

        const Vec2 waypoint = routeTurn ? routeTurn->entry : plannedPath[reached];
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

        double arrivalSpeed = 0.0;
        if (!routeTurn && !hasReturnOrder() && reached + 1 < plannedPath.size()) {
            const Vec2 outgoing = plannedPath[reached + 1] - waypoint;
            const double turnAngle = std::abs(headingDifference(targetHeading, std::atan2(outgoing.y, outgoing.x)));
            if (outgoing.length() > 0.0 && turnAngle <= headingTolerance) {
                const double accelerationReach = std::hypot(pathVelocity.length(),
                    std::sqrt(maxAcceleration) * std::sqrt(distance) * std::sqrt(2.0));
                arrivalSpeed = std::min({maxSpeed, accelerationReach,
                    std::sqrt(maxAcceleration) * std::sqrt(outgoing.length()) * std::sqrt(2.0)});
            } else {
                routeTurn = planTurn(position, waypoint, plannedPath[reached + 1], pathVelocity.length(), allowsMovement);
            }
        }
        const Vec2 destination = routeTurn ? routeTurn->entry : waypoint;
        if (routeTurn) {
            arrivalSpeed = routeTurn->speed;
        }
        const double remainingDistance = position.distanceTo(destination);
        const WaypointStep step = advanceToWaypoint(
            remainingDistance, pathVelocity.length(), maxSpeed, maxAcceleration, remainingTime, arrivalSpeed);
        const Vec2 nextPosition = step.arrived ? destination :
            position + direction * std::min(remainingDistance, step.travel.distance);
        if (allowsMovement && !allowsMovement(position, nextPosition)) {
            pathVelocity = {};
            routeTurn.reset();
            break;
        }

        position = nextPosition;
        pathVelocity = direction * step.travel.speed;
        remainingTime -= step.elapsed;
        // The position can round to the waypoint at the end of a braking step.
        if (step.arrived || position.distanceTo(destination) == 0.0) {
            pathVelocity = direction * arrivalSpeed;
            if (routeTurn) {
                routeTurn->entered = true;
            } else {
                ++reached;
            }
        } else {
            break;
        }
    }

    gps.update(position);
    setPosition(position);
    headingRad = pathHeading;
    if (reached == plannedPath.size()) {
        completePath(dt, poweredSeconds - remainingTime);
    } else {
        nextWaypoint = reached;
        velocity = pathVelocity;
        consumeEnergyForStep(dt);
    }
}

void UAV::updateWithSteering(double dt, Vec2 desiredVelocity, bool avoidanceActive, const MovementCheck& allowsMovement) {
    validateTimeStep(dt);
    const Vec2 requested = limitVelocity(desiredVelocity);
    if (!flightState.acceptsSteering()) {
        updateAlongPath(dt, allowsMovement);
        return;
    }
    routeTurn.reset();

    const auto skipReachedWaypoints = [this](std::size_t index, Vec2 position) {
        while (index < plannedPath.size() && position.distanceTo(plannedPath[index]) == 0.0) {
            ++index;
        }
        return index;
    };
    const Vec2 start = getPosition();
    std::size_t reached = skipReachedWaypoints(nextWaypoint, start);
    if (!plannedPath.empty() && reached == plannedPath.size()) {
        completePath(dt, 0.0);
        return;
    }

    const double travelTime = poweredTime(dt);
    double arrivalTime = travelTime;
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
            arrivalTime = step.elapsed;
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
        completePath(dt, arrivalTime);
    } else {
        flightState.finishSteering(!plannedPath.empty(), avoidanceActive);
        consumeEnergyForStep(dt);
    }
}

UAVSnapshot UAV::getSnapshot() const {
    UAVSnapshot snapshot;
    snapshot.id = getId();
    snapshot.type = getType();
    snapshot.position = getPosition();
    snapshot.headingRad = headingRad;
    snapshot.speed = velocity.length();
    snapshot.batteryPct = battery.percentage();
    snapshot.flightMode = flightState.mode();
    snapshot.commStatus = commStatus;
    snapshot.plannedPath.assign(plannedPath.begin() + nextWaypoint, plannedPath.end());
    snapshot.velocity = velocity;
    snapshot.target = target;
    snapshot.maxSpeed = maxSpeed;
    snapshot.commRange = transceiver.getRange();
    const auto emergencyReason = flightState.emergencyReason();
    if (!emergencyReason.empty()) {
        snapshot.emergencyReason.emplace(emergencyReason);
    }
    return snapshot;
}

Vec2 UAV::getGpsPosition() const {
    return gps.getReportedPosition();
}

Vec2 UAV::getTarget() const noexcept {
    return target;
}

FlightMode UAV::getFlightMode() const noexcept {
    return flightState.mode();
}

bool UAV::needsBatteryReturn(const std::optional<ReturnEnergyEstimate>& estimate) const {
    const double budgetWh = estimate ? estimate->requiredWh + estimate->reserveWh :
        battery.getCapacityWh() * returnReserveRatio;
    return acceptsRoute() && !hasReturnOrder() && battery.remainingEnergyWh() <= budgetWh;
}

std::optional<ReturnEnergyEstimate> UAV::estimateReturnEnergy(const std::vector<Vec2>& waypoints) const noexcept {
    // Installing a route resets velocity. Each waypoint leg starts and ends at rest.
    double seconds = 0.0;
    auto position = getPosition();
    double heading = headingRad;
    for (const Vec2 waypoint : waypoints) {
        const Vec2 offset = waypoint - position;
        const double distance = offset.length();
        if (distance == 0.0) {
            continue;
        }
        if (maxSpeed == 0.0 || !std::isfinite(distance)) {
            return std::nullopt;
        }
        const double nextHeading = std::atan2(offset.y / distance, offset.x / distance);
        const double turn = std::abs(headingDifference(heading, nextHeading));
        if (turn > headingTolerance) {
            seconds += turn / maxTurnRateRadPerSec;
        }
        seconds += advanceToWaypoint(distance, 0.0, maxSpeed, maxAcceleration,
                                     std::numeric_limits<double>::infinity()).elapsed;
        position = waypoint;
        heading = nextHeading;
    }
    const double requiredWh = seconds * energyRateWhPerSecond();
    if (!std::isfinite(seconds) || !std::isfinite(requiredWh)) {
        return std::nullopt;
    }
    return ReturnEnergyEstimate{requiredWh, battery.getCapacityWh() * returnReserveRatio};
}

bool UAV::hasEnergyForReturn(const ReturnEnergyEstimate& estimate) const noexcept {
    const double availableWh = battery.remainingEnergyWh();
    const double tolerance = std::numeric_limits<double>::epsilon() *
        std::max(availableWh, estimate.requiredWh) * 8.0;
    return estimate.requiredWh - availableWh <= tolerance;
}

bool UAV::hasReturnOrder() const noexcept {
    return flightState.hasReturnOrder();
}

bool UAV::acceptsRoute() const noexcept {
    return !flightState.isStopped();
}

FlightMode UAV::previewReturnHome(Vec2 base) const noexcept {
    return flightState.previewReturnHome(getPosition().distanceTo(base) == 0.0);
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
    if (flightState.isStopped()) {
        return;
    }
    velocity = limited;
    routeTurn.reset();
    if (velocity.x != 0.0 || velocity.y != 0.0) {
        headingRad = std::atan2(velocity.y, velocity.x);
    }
}

void UAV::setTarget(Vec2 newTarget) {
    if (!isFinitePoint(newTarget)) {
        throw std::invalid_argument("UAV target must have finite coordinates.");
    }
    if (target.x != newTarget.x || target.y != newTarget.y) {
        if (flightState.hasReturnOrder()) {
            throw std::logic_error("The UAV is reserved for a low-battery return until reset.");
        }
        changeMissionTarget(newTarget);
        onMissionTargetChanged(newTarget);
    }
}

void UAV::changeMissionTarget(Vec2 newTarget) noexcept {
    clearPlannedPath();
    target = newTarget;
    flightState.changeTarget();
}

void UAV::setPlannedPath(std::vector<Vec2> remainingWaypoints, FlightMode routeMode) {
    Vec2 previous = getPosition();
    for (const Vec2 waypoint : remainingWaypoints) {
        if (!isFinitePoint(waypoint) || !std::isfinite(previous.distanceTo(waypoint))) {
            throw std::invalid_argument("UAV paths must have finite waypoints and segment lengths.");
        }
        previous = waypoint;
    }
    if (!acceptsRoute()) {
        return;
    }
    plannedPath = std::move(remainingWaypoints);
    nextWaypoint = 0;
    routeTurn.reset();
    if (plannedPath.empty() || hasReturnOrder() || routeMode == FlightMode::ReturningHome) {
        velocity = {};
    }
    flightState.assignRoute(routeMode, !plannedPath.empty());
    if (plannedPath.empty() && !hasReturnOrder()) {
        onMissionArrival();
    }
}

void UAV::clearPlannedPath(bool preserveVelocity) noexcept {
    discardPath(preserveVelocity);
    flightState.clearRoute();
}

void UAV::discardPath(bool preserveVelocity) noexcept {
    plannedPath.clear();
    nextWaypoint = 0;
    routeTurn.reset();
    if (!preserveVelocity) {
        velocity = {};
    }
}

void UAV::completePath(double dt, double arrivalTime) {
    discardPath();
    flightState.completeRoute();
    if (hasReturnOrder()) {
        consumeEnergyForStep(arrivalTime);
        return;
    }

    const double arrivingRate = energyRateWhPerSecond();
    onMissionArrival();
    const double parkedRate = energyRateWhPerSecond();
    const double energyWh = arrivingRate == parkedRate ? arrivingRate * dt :
        arrivingRate * arrivalTime + parkedRate * (dt - arrivalTime);
    consumeEnergyWh(std::min(energyWh, battery.remainingEnergyWh()));
}

void UAV::setFlightMode(FlightMode newMode) noexcept {
    flightState.requestMode(newMode);
    if (flightState.isStopped()) {
        velocity = {};
    }
}

void UAV::setCommStatus(CommStatus newStatus) noexcept {
    commStatus = newStatus;
}

void UAV::orderReturnHome(Vec2 base) {
    if (!isFinitePoint(base)) {
        throw std::invalid_argument("UAV return base must have finite coordinates.");
    }
    if (!flightState.hasReturnOrder() && !flightState.isStopped()) {
        discardPath();
        target = base;
        flightState.orderReturnHome(getPosition().distanceTo(base) == 0.0);
    }
}

void UAV::enterEmergency(std::string reason) noexcept {
    flightState.enterEmergency(std::move(reason));
    if (flightState.mode() == FlightMode::Emergency) {
        discardPath();
    }
}

double UAV::currentPowerWatts() const noexcept {
    return basePowerWatts;
}

double UAV::energyRateWhPerSecond() const noexcept {
    return currentPowerWatts() / secondsPerHour;
}

double UAV::poweredTime(double dt) const noexcept {
    if (battery.isEmpty()) {
        return 0.0;
    }
    const double rate = energyRateWhPerSecond();
    if (rate == 0.0) {
        return dt;
    }
    return std::min(dt, battery.remainingEnergyWh() / rate);
}

void UAV::consumeEnergyForStep(double dt) {
    consumeEnergyWh(std::min(energyRateWhPerSecond() * dt, battery.remainingEnergyWh()));
}

void UAV::consumeEnergyWh(double amount) {
    battery.consumeWh(amount);
    if (battery.isEmpty()) {
        velocity = {};
        flightState.depleteBattery();
    }
}
