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
constexpr double turnTrimRatio = 0.25;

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

// Inverse of advanceSpeed for a positive target speed. The ramp may end
// before the next collision sample, in which case the rest is cruise.
double timeToTravel(double distance, double speed, double targetSpeed, double acceleration) {
    const double rampTime = std::abs(speed - targetSpeed) / acceleration;
    const double rampDistance = (speed + targetSpeed) * 0.5 * rampTime;
    if (distance >= rampDistance) {
        return rampTime + (distance - rampDistance) / targetSpeed;
    }
    const double squaredChange = std::copysign(2.0 * acceleration * distance, targetSpeed - speed);
    const double endSpeed = std::sqrt(std::max(0.0, speed * speed + squaredChange));
    return 2.0 * distance / (speed + endSpeed);
}

double stoppingDistance(double speed, double acceleration) {
    return (0.5 * speed) * (speed / acceleration);
}

double brakingSpeed(double distance, double acceleration) {
    return std::sqrt(acceleration) * std::sqrt(distance) * std::sqrt(2.0);
}

// Called only when the far end of the look-ahead segment is blocked.
double clearDistance(Vec2 start, Vec2 direction, double far, const UAV::MovementCheck& allowsMovement) {
    double near = 0.0;
    for (int i = 0; i < 24; ++i) {
        const double mid = (near + far) * 0.5;
        if (allowsMovement(start, start + direction * mid)) {
            near = mid;
        } else {
            far = mid;
        }
    }
    return near;
}

// Rejoin only a leg the actual movement intersected, never its extension.
bool crossesLeg(Vec2 from, Vec2 to, Vec2 entry, Vec2 exit) {
    const auto cross = [](Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; };
    const Vec2 movement = to - from;
    const Vec2 leg = exit - entry;
    const double determinant = cross(movement, leg);
    const double forward = movement.x * leg.x + movement.y * leg.y;
    if (determinant == 0.0 || forward <= 0.0) {
        return false;
    }
    const double alongMovement = cross(entry - from, leg) / determinant;
    const double alongLeg = cross(entry - from, movement) / determinant;
    return alongMovement > 0.0 && alongMovement <= 1.0 && alongLeg > 0.0 && alongLeg < 1.0;
}

std::size_t followingWaypoint(const std::vector<Vec2>& waypoints, std::size_t index) {
    const Vec2 point = waypoints[index++];
    while (index < waypoints.size() && point.distanceTo(waypoints[index]) == 0.0) {
        ++index;
    }
    return index;
}

WaypointStep advanceToWaypoint(double distance, double speed, double speedLimit,
                               double acceleration, double dt, double arrivalSpeed = 0.0) {
    if (distance == 0.0) {
        return {{0.0, arrivalSpeed}, 0.0, true};
    }
    const double brakeDistance = (0.5 * speed + 0.5 * arrivalSpeed) *
        (std::max(0.0, speed - arrivalSpeed) / acceleration);
    if (brakeDistance >= distance) {
        // An incoming steering command can leave too little distance to brake
        // fully. Brake as much as possible and stop at the waypoint itself.
        const double arrivalTime = (distance / speed) *
            (2.0 / (1.0 + std::sqrt(std::max(0.0, 1.0 - distance / stoppingDistance(speed, acceleration)))));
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

void UAV::stepFlight(double dt, const SteeringCommand* steering, const MovementCheck& allowsMovement,
                     bool sharedTarget) {
    movementBlocked = false;
    const bool returningHome = flightState.hasReturnOrder();
    const SteeringCommand* request = returningHome || flightState.acceptsSteering() ? steering : nullptr;
    const FlightBehavior& behavior = selectFlightBehavior(returningHome, request);
    const FlightMotion motion = behavior.computeDesiredMotion(request);
    if (motion.kind == FlightMotionKind::FollowRoute) {
        updateAlongPath(dt, allowsMovement);
    } else {
        updateWithSteering(dt, motion.desiredVelocity, motion.kind == FlightMotionKind::Evade,
                           allowsMovement, sharedTarget);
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
                                           double speed, double speedLimit, const MovementCheck& allowsMovement) const {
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

    const Vec2 inboundDirection = inbound.normalized();
    const Vec2 outboundDirection = outbound.normalized();
    const double maxTrim = turnTrimRatio * std::min(incomingLength, outgoingLength);
    for (const double scale : {1.0, 0.5, 0.25, 0.125}) {
        // A tighter arc can fit between the waypoint and nearby obstacles.
        const double trim = maxTrim * scale;
        const Vec2 entry = waypoint - inboundDirection * trim;
        const Vec2 exit = waypoint + outboundDirection * trim;
        const double radius = trim / std::tan(angle / 2.0);
        const double approachLength = position.distanceTo(entry);
        const double turnSpeed = std::min({speedLimit, radius * maxTurnRateRadPerSec,
            std::sqrt(maxAcceleration) * std::sqrt(radius), brakingSpeed(approachLength, maxAcceleration),
            brakingSpeed((outgoingLength - trim) * (1.0 - turnTrimRatio), maxAcceleration)});
        if (turnSpeed <= 0.0 || !std::isfinite(radius) || radius <= 0.0 ||
            turnSpeed / radius == 0.0 ||
            entry.distanceTo(waypoint) == 0.0 || exit.distanceTo(waypoint) == 0.0 ||
            stoppingDistance(speed, maxAcceleration) - stoppingDistance(turnSpeed, maxAcceleration) > approachLength) {
            continue;
        }

        RouteTurn turn{entry, exit, heading, sweep, radius, turnSpeed};
        if (allowsMovement) {
            Vec2 previous = entry;
            bool clear = true;
            for (double offset = maxTurnSegmentAngle; offset < angle; offset += maxTurnSegmentAngle) {
                const Vec2 point = turn.pointAt(offset);
                if (!allowsMovement(previous, point)) {
                    clear = false;
                    break;
                }
                previous = point;
            }
            if (!clear || !allowsMovement(previous, exit)) {
                continue;
            }
        }
        return turn;
    }
    return std::nullopt;
}

void UAV::updateAlongPath(double dt, const MovementCheck& allowsMovement) {
    followRoute(dt, maxSpeed, allowsMovement);
}

void UAV::followRoute(double dt, double speedLimit, const MovementCheck& allowsMovement) {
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

    RouteMotion motion{getPosition(), velocity, headingRad, nextWaypoint, routeCorner};
    const double elapsed = advanceRoute(motion, plannedPath, poweredTime(dt), speedLimit, allowsMovement);
    movementBlocked = motion.blocked;
    gps.update(motion.position);
    setPosition(motion.position);
    headingRad = motion.heading;
    if (motion.waypoint == plannedPath.size()) {
        completePath(dt, elapsed);
    } else {
        nextWaypoint = motion.waypoint;
        velocity = motion.velocity;
        routeCorner = motion.corner;
        consumeEnergyForStep(dt);
    }
}

double UAV::advanceRoute(RouteMotion& motion, const std::vector<Vec2>& waypoints,
                         double duration, double speedLimit, const MovementCheck& allowsMovement) const {
    auto& [position, pathVelocity, pathHeading, reached, corner, blocked] = motion;
    double elapsedTotal = 0.0;
    double remainingTime = duration;
    const auto spendTime = [&](double elapsed) {
        elapsedTotal += elapsed;
        remainingTime -= elapsed;
    };

    while (reached < waypoints.size()) {
        if (corner && corner->turn && corner->turn->entered) {
            if (remainingTime == 0.0) {
                break;
            }
            auto& turn = *corner->turn;
            const double totalAngle = std::abs(turn.sweep);
            const double remainingAngle = totalAngle - turn.progress;
            // A steering limit applies to this tick only. Keep the geometric
            // speed limit separate so the aircraft can accelerate again.
            const double targetSpeed = std::min(speedLimit, turn.speed);
            const double rate = turn.speed / turn.radius;
            const double angleStep = std::min(remainingAngle, maxTurnSegmentAngle);
            double elapsed = std::min(remainingTime, angleStep / rate);
            double speed = pathVelocity.length();
            double angle = elapsed * rate;
            bool finished = remainingAngle / rate <= elapsed;
            if (targetSpeed < turn.speed || std::abs(speed - turn.speed) > 1e-12) {
                // Solve for the time to the next collision sample or the
                // exit. Only the unused part of the tick goes to the next leg.
                const double segmentTime = timeToTravel(angleStep * turn.radius, speed, targetSpeed, maxAcceleration);
                elapsed = std::min(remainingTime, segmentTime);
                const auto step = advanceSpeed(speed, targetSpeed, maxAcceleration, elapsed);
                speed = step.speed;
                angle = step.distance / turn.radius;
                finished = elapsed >= segmentTime && angleStep == remainingAngle;
            } else {
                speed = turn.speed;
            }
            turn.progress = finished ? totalAngle : std::min(totalAngle, turn.progress + angle);
            const Vec2 nextPosition = finished ? turn.exit : turn.pointAt(turn.progress);
            if (allowsMovement && !allowsMovement(position, nextPosition)) {
                pathVelocity = {};
                corner.reset();
                blocked = true;
                break;
            }
            position = nextPosition;
            pathHeading = std::remainder(turn.entryHeading + std::copysign(turn.progress, turn.sweep), twoPi);
            pathVelocity = headingDirection(pathHeading) * speed;
            spendTime(elapsed);
            if (finished) {
                reached = followingWaypoint(waypoints, reached);
                corner.reset();
            }
            continue;
        }

        const Vec2 waypoint = waypoints[reached];
        const Vec2 offset = waypoint - position;
        const double distance = offset.length();
        if (distance == 0.0) {
            reached = followingWaypoint(waypoints, reached);
            corner.reset();
            continue;
        }
        if (remainingTime == 0.0 || speedLimit == 0.0 || !std::isfinite(distance)) {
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
                    blocked = true;
                    break;
                }
                position = nextPosition;
                pathVelocity = pathVelocity.normalized() * braking.speed;
                spendTime(brakingTime);
                continue;
            }

            const double timeToTurn = turn / maxTurnRateRadPerSec;
            if (timeToTurn >= remainingTime) {
                pathHeading = turnToward(pathHeading, targetHeading, maxTurnRateRadPerSec * remainingTime);
                spendTime(remainingTime);
                break;
            }
            spendTime(timeToTurn);
        }
        pathHeading = targetHeading;

        // Evaluate the corner once per leg so simulation ticks and the energy estimate
        // choose the same geometry from the same approach.
        if (!corner) {
            corner.emplace();
            const std::size_t next = followingWaypoint(waypoints, reached);
            if (next < waypoints.size()) {
                const Vec2 outgoing = waypoints[next] - waypoint;
                const double outgoingHeading = std::atan2(outgoing.y, outgoing.x);
                const double turnAngle = std::abs(headingDifference(targetHeading, outgoingHeading));
                if (turnAngle <= headingTolerance) {
                    double brakingRoom = outgoing.length();
                    const std::size_t after = followingWaypoint(waypoints, next);
                    if (after < waypoints.size()) {
                        const Vec2 onward = waypoints[after] - waypoints[next];
                        if (std::abs(headingDifference(outgoingHeading, std::atan2(onward.y, onward.x))) >
                            headingTolerance) {
                            brakingRoom *= 1.0 - turnTrimRatio;
                        }
                    }
                    const double reachable = std::hypot(pathVelocity.length(), brakingSpeed(distance, maxAcceleration));
                    corner->arrivalSpeed = std::min({speedLimit, reachable, brakingSpeed(brakingRoom, maxAcceleration)});
                } else {
                    corner->turn = planTurn(position, waypoint, waypoints[next], pathVelocity.length(),
                                            speedLimit, allowsMovement);
                    if (corner->turn) {
                        corner->arrivalSpeed = corner->turn->speed;
                    }
                }
            }
        }
        const double arrivalSpeed = corner->arrivalSpeed;
        const Vec2 destination = corner->turn ? corner->turn->entry : waypoint;
        const double remainingDistance = position.distanceTo(destination);
        WaypointStep step = advanceToWaypoint(
            remainingDistance, pathVelocity.length(), std::max(speedLimit, arrivalSpeed),
            maxAcceleration, remainingTime, arrivalSpeed);
        if (!std::isfinite(step.elapsed)) {
            break;
        }
        // Steering may have moved the UAV off the planned polyline. The
        // segment back to the next waypoint can now cut through an obstacle.
        const double lookAhead = std::min(remainingDistance,
            step.travel.distance + stoppingDistance(step.travel.speed, maxAcceleration));
        if (allowsMovement && lookAhead > 0.0 &&
            !allowsMovement(position, position + direction * lookAhead)) {
            const double clear = clearDistance(position, direction, lookAhead, allowsMovement);
            step = advanceToWaypoint(std::max(0.0, clear - 1e-5), pathVelocity.length(),
                                     speedLimit, maxAcceleration, remainingTime);
            const Vec2 stop = position + direction * step.travel.distance;
            if (!allowsMovement(position, stop)) {
                pathVelocity = {};
                blocked = true;
            } else {
                position = stop;
                pathVelocity = direction * step.travel.speed;
                spendTime(step.elapsed);
                blocked = step.arrived;
            }
            corner.reset();
            break;
        }
        const Vec2 nextPosition = step.arrived ? destination :
            position + direction * std::min(remainingDistance, step.travel.distance);
        if (allowsMovement && !allowsMovement(position, nextPosition)) {
            pathVelocity = {};
            corner.reset();
            blocked = true;
            break;
        }

        position = nextPosition;
        pathVelocity = direction * step.travel.speed;
        spendTime(step.elapsed);
        // The position can round to the waypoint at the end of a braking step.
        if (step.arrived || position.distanceTo(destination) == 0.0) {
            pathVelocity = direction * arrivalSpeed;
            if (corner->turn) {
                corner->turn->entered = true;
            } else {
                reached = followingWaypoint(waypoints, reached);
                corner.reset();
            }
        } else {
            break;
        }
    }

    return elapsedTotal;
}

void UAV::updateWithSteering(double dt, Vec2 desiredVelocity, bool avoidanceActive,
                             const MovementCheck& allowsMovement, bool sharedTarget) {
    validateTimeStep(dt);
    const Vec2 requested = limitVelocity(desiredVelocity);
    if (!flightState.acceptsSteering()) {
        updateAlongPath(dt, allowsMovement);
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
        completePath(dt, 0.0);
        return;
    }

    const double requestedSpeed = requested.length();
    if (requestedSpeed > 0.0 && reached < plannedPath.size()) {
        const Vec2 offset = plannedPath[reached] - start;
        const double requestedHeading = std::atan2(requested.y, requested.x);
        const double waypointHeading = std::atan2(offset.y, offset.x);
        const bool aligned = std::abs(headingDifference(requestedHeading, waypointHeading)) <= headingTolerance;
        const bool intermediate = followingWaypoint(plannedPath, reached) < plannedPath.size();
        // Navigation predicts a turn in place when resuming an aligned route
        // from rest. The last leg must use that rule too, even after avoidance.
        if (aligned && !avoidanceActive && !intermediate && velocity.length() <= 1e-6) {
            followRoute(dt, requestedSpeed, allowsMovement);
            return;
        }
        // An aligned avoidance request can keep the route's braking profile
        // until the turn starts. Never turn away from an avoidance command.
        const double straightRoom = routeCorner && routeCorner->turn ?
            start.distanceTo(routeCorner->turn->entry) : offset.length() * (1.0 - turnTrimRatio);
        const bool straightStep = std::abs(headingDifference(headingRad, waypointHeading)) <= headingTolerance &&
            std::max(velocity.length(), requestedSpeed) * dt < straightRoom;
        if (aligned && !avoidanceActive && intermediate && routeCorner && routeCorner->arrivalSpeed > 0.0) {
            const auto& arc = routeCorner->turn;
            if (!arc || !arc->entered) {
                // A collinear transition has no trim. Braking can continue on
                // the next leg instead of snapping to zero at the join.
                const double room = arc ? straightRoom : offset.length();
                const double stop = stoppingDistance(velocity.length(), maxAcceleration);
                const double minimum = brakingSpeed(std::max(0.0, stop - room), maxAcceleration);
                const double reachable = std::hypot(velocity.length(), brakingSpeed(room, maxAcceleration));
                const double limit = arc ? arc->speed : routeCorner->arrivalSpeed;
                routeCorner->arrivalSpeed = std::min({limit, reachable, std::max(requestedSpeed, minimum)});
            }
            followRoute(dt, requestedSpeed, allowsMovement);
            return;
        }
        if (intermediate && aligned && (!avoidanceActive || straightStep) &&
            (!routeCorner || routeCorner->arrivalSpeed <= requestedSpeed)) {
            followRoute(dt, requestedSpeed, allowsMovement);
            if (avoidanceActive) {
                flightState.finishSteering(!plannedPath.empty(), true);
            }
            return;
        }
    }
    routeCorner.reset();

    const double travelTime = poweredTime(dt);
    double arrivalTime = travelTime;
    double nextHeading = requestedSpeed > 0.0 ?
        turnToward(headingRad, std::atan2(requested.y, requested.x), maxTurnRateRadPerSec * travelTime) :
        headingRad;
    Vec2 direction = headingDirection(nextHeading);
    const double speed = velocity.length();
    // A UAV with a turn-rate limit cannot instantaneously follow a sideways
    // velocity request. Brake before a sharp maneuver rather than maintaining
    // full forward speed while its heading catches up.
    const double headingError = requestedSpeed > 0.0 ?
        std::abs(headingDifference(headingRad, std::atan2(requested.y, requested.x))) : 0.0;
    // When stationary there is no forward momentum to scrub off: preserve
    // normal takeoff acceleration (and the established Core steering behavior).
    // Once moving, brake ahead of sharp direction changes.
    const double turnSpeedFactor = speed > 1e-6 ?
        std::max(0.15, std::cos(std::min(headingError, twoPi * 0.25))) : 1.0;
    double controlledSpeed = requestedSpeed * turnSpeedFactor;
    const double reactionDistance = speed * travelTime;
    // A small turn near a tangent can put the obstacle *inside* the
    // stopping distance. Keep the last safe heading while braking instead.
    const double stopDistance = stoppingDistance(speed, maxAcceleration);
    if (allowsMovement && speed > 0.0 && nextHeading != headingRad &&
        !allowsMovement(start, start + direction * stopDistance) &&
        allowsMovement(start, start + headingDirection(headingRad) * stopDistance)) {
        nextHeading = headingRad;
        direction = headingDirection(headingRad);
        controlledSpeed = 0.0;
    }
    const double far = stoppingDistance(std::max(speed, controlledSpeed), maxAcceleration) + reactionDistance;
    if (allowsMovement && controlledSpeed > 0.0 && travelTime > 0.0 &&
        std::isfinite(far) && !allowsMovement(start, start + direction * far)) {
        const double near = clearDistance(start, direction, far, allowsMovement);
        controlledSpeed = std::min(controlledSpeed,
            brakingSpeed(std::max(0.0, near - reactionDistance), maxAcceleration));
        movementBlocked = near <= 1e-4;
    }
    SpeedStep travel = advanceSpeed(speed, controlledSpeed, maxAcceleration, travelTime);
    Vec2 end = start + direction * travel.distance;
    if (!avoidanceActive && reached < plannedPath.size() && requestedSpeed > 0.0) {
        const Vec2 waypoint = plannedPath[reached];
        const Vec2 offset = waypoint - start;
        const double distance = offset.length();
        const double waypointHeading = std::atan2(offset.y, offset.x);
        if (distance > 0.0 && controlledSpeed > 0.0 &&
            std::abs(headingDifference(nextHeading, waypointHeading)) <= headingTolerance) {
            const WaypointStep step = advanceToWaypoint(
                distance, speed, controlledSpeed, maxAcceleration, travelTime);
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
        movementBlocked = true;
    }
    headingRad = nextHeading;

    // Avoid sending a UAV back to a crowded corner after it has already
    // crossed onto the following leg under an avoidance command.
    if (avoidanceActive && !sharedTarget && reached + 1 < plannedPath.size() &&
        crossesLeg(start, getPosition(), plannedPath[reached], plannedPath[reached + 1]) &&
        getPosition().distanceTo(plannedPath[reached + 1]) > stoppingDistance(velocity.length(), maxAcceleration) &&
        (!allowsMovement || allowsMovement(getPosition(), plannedPath[reached + 1]))) {
        ++reached;
    }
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
    snapshot.landedAtBase = flightState.hasReturnedHome();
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

std::optional<ReturnEnergyEstimate> UAV::estimateReturnEnergy(
    const std::vector<Vec2>& waypoints, const MovementCheck& allowsMovement) const {
    // Installing the return route starts the UAV at rest, on its current heading.
    RouteMotion motion{getPosition(), {}, headingRad, 0, std::nullopt};
    const double seconds = advanceRoute(motion, waypoints, std::numeric_limits<double>::infinity(),
                                        maxSpeed, allowsMovement);
    const double requiredWh = seconds * energyRateWhPerSecond();
    if (motion.waypoint != waypoints.size() || !std::isfinite(seconds) || !std::isfinite(requiredWh)) {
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

Vec2 UAV::brakingPosition() const noexcept {
    return getPosition() + velocity.normalized() * stoppingDistance(velocity.length(), maxAcceleration);
}

Vec2 UAV::transitionWaypoint() const noexcept {
    // Even if planTurn trims the maximum fraction of the incoming leg,
    // retain a full stopping distance before the entry to the arc.
    return getPosition() + (brakingPosition() - getPosition()) * (1.0 / (1.0 - turnTrimRatio));
}

bool UAV::canCarryVelocityInto(const std::vector<Vec2>& waypoints) const noexcept {
    const Vec2 position = getPosition();
    const auto first = std::find_if(waypoints.begin(), waypoints.end(), [position](Vec2 waypoint) {
        return waypoint.distanceTo(position) > 0.0;
    });
    if (first == waypoints.end()) {
        return false;
    }
    const Vec2 offset = *first - position;
    const double routeHeading = std::atan2(offset.y, offset.x);
    return std::abs(headingDifference(headingRad, routeHeading)) <= headingTolerance &&
           stoppingDistance(velocity.length(), maxAcceleration) <= offset.length();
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
    routeCorner.reset();
    if (velocity.x != 0.0 || velocity.y != 0.0) {
        headingRad = std::atan2(velocity.y, velocity.x);
    }
}

void UAV::setTarget(Vec2 newTarget, bool preserveVelocity) {
    if (!isFinitePoint(newTarget)) {
        throw std::invalid_argument("UAV target must have finite coordinates.");
    }
    if (target.x != newTarget.x || target.y != newTarget.y) {
        if (flightState.hasReturnOrder()) {
            throw std::logic_error("The UAV is reserved for a low-battery return until reset.");
        }
        changeMissionTarget(newTarget, preserveVelocity);
        onMissionTargetChanged(newTarget);
    }
}

void UAV::changeMissionTarget(Vec2 newTarget, bool preserveVelocity) noexcept {
    clearPlannedPath(preserveVelocity);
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
    routeCorner.reset();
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
    routeCorner.reset();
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
