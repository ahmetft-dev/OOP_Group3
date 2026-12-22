#include "navigation/NavigationService.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

namespace {

constexpr double formationGain = 0.4;
constexpr double boidsWeight = 0.1;
constexpr double formationSlewRate = 0.65; // radians / second
constexpr double fullCircle = 6.28318530717958647692;

bool continuesStraight(Vec2 incoming, Vec2 outgoing) {
    const double incomingScale = std::max(std::abs(incoming.x), std::abs(incoming.y));
    const double outgoingScale = std::max(std::abs(outgoing.x), std::abs(outgoing.y));
    return incomingScale > 0.0 && outgoingScale > 0.0 &&
           incoming.x / incomingScale == outgoing.x / outgoingScale &&
           incoming.y / incomingScale == outgoing.y / outgoingScale;
}

Vec2 limitSpeed(Vec2 velocity, double maxSpeed) {
    const double speed = velocity.length();

    if (speed > maxSpeed && speed > 0.0) {
        return velocity * (maxSpeed / speed);
    }

    return velocity;
}

bool canReceiveSteering(const UAVSnapshot& uav) {
    if (!std::isfinite(uav.maxSpeed) || uav.maxSpeed <= 0.0 ||
        !std::isfinite(uav.batteryPct) || uav.batteryPct <= 20.0) {
        return false;
    }

    return uav.flightMode != FlightMode::ReturningHome &&
           uav.flightMode != FlightMode::Emergency &&
           uav.flightMode != FlightMode::Completed;
}

bool intersectsZone(Vec2 start, Vec2 end, const ZoneSpec& zone) {
    const Vec2 delta = end - start;

    if (zone.shape == ZoneShape::Circle) {
        const double squared = delta.x * delta.x + delta.y * delta.y;

        if (squared <= 1e-12) {
            return start.distanceTo(zone.position) <= zone.radius;
        }

        const Vec2 offset = zone.position - start;
        const double projection = (offset.x * delta.x + offset.y * delta.y) / squared;
        const double t = std::clamp(projection, 0.0, 1.0);
        const Vec2 closest = start + delta * t;

        return closest.distanceTo(zone.position) <= zone.radius;
    }

    if (zone.shape == ZoneShape::Rectangle) {
        double enter = 0.0;
        double leave = 1.0;

        const auto overlapsAxis = [&enter, &leave](double p, double d, double low, double high) {
            if (std::abs(d) < 1e-12) {
                return p >= low && p <= high;
            }

            double first = (low - p) / d;
            double second = (high - p) / d;

            if (first > second) {
                std::swap(first, second);
            }

            enter = std::max(enter, first);
            leave = std::min(leave, second);
            return enter <= leave;
        };

        return overlapsAxis(start.x, delta.x, zone.position.x, zone.position.x + zone.width) &&
               overlapsAxis(start.y, delta.y, zone.position.y, zone.position.y + zone.height);
    }

    return true;
}

bool hasClearSegment(const WorldSnapshot& world, Vec2 start, Vec2 goal) {
    if (!std::isfinite(goal.x) || !std::isfinite(goal.y) ||
        goal.x < 0.0 || goal.y < 0.0 ||
        goal.x >= world.map.width || goal.y >= world.map.height) {
        return false;
    }

    for (const auto& zone : world.obstacles) {
        if (intersectsZone(start, goal, zone)) {
            return false;
        }
    }

    for (const auto& zone : world.noFlyZones) {
        if (intersectsZone(start, goal, zone)) {
            return false;
        }
    }

    return true;
}


// A circle or V formation is a shared mission, not a way to hold unrelated
// destination points together. If the final mission destinations cannot fit
// within the formation footprint, allow Core to pursue each individual route.
// Otherwise followers can keep a completed leader's old slot indefinitely,
// or a promoted follower can try to revisit stale waypoints behind obstacles.
bool missionGoalsSupportFormation(const WorldSnapshot& world) {
    if (world.uavs.size() < 2 || world.formation == FormationType::None) {
        return true;
    }
    const double count = static_cast<double>(world.uavs.size());
    const double pi = std::acos(-1.0);
    // Matches the current FormationController spacing (V=60, Circle=70).
    const double maxDiameter = world.formation == FormationType::Circle
        ? 70.0 / std::sin(pi / count)
        : 2.0 * 60.0 * std::ceil(count / 2.0) * std::sqrt(2.0);
    const double margin = 20.0; // Tolerance for nonidentical mission endpoints.
    for (std::size_t i = 0; i < world.uavs.size(); ++i) {
        for (std::size_t j = i + 1; j < world.uavs.size(); ++j) {
            if (world.uavs[i].target.distanceTo(world.uavs[j].target) > maxDiameter + margin) {
                return false;
            }
        }
    }
    return true;
}

}

void NavigationService::configureFromScenario(const Scenario& scenario) {
    auto next = std::make_unique<DynamicReplanner>(scenario);
    replanner_ = std::move(next);
    // Keep the current collision-free routing map in sync with the A* planner.
    routingWorld_ = {};
    routingWorld_.map = scenario.map;
    routingWorld_.obstacles = scenario.obstacles;
    routingWorld_.noFlyZones = scenario.noFlyZones;
    formationHeading_.reset();
    formationLeaderId_ = -1;
    previousFormation_ = FormationType::None;
    collision_.reset();
    for (const auto& spec : scenario.uavs) {
        collision_.setMotionLimits(spec.id,
            {spec.maxTurnRateRadPerSec, spec.maxAcceleration});
    }
}

PathResult NavigationService::planPath(Vec2 start, Vec2 goal) {
    if (!replanner_) {
        throw std::logic_error("NavigationService is not configured");
    }

    auto result = replanner_->planPath(start, goal);
    // Short, unobstructed hops should fly directly, not introduce a grid-centre
    // detour with two sharp turns. This matters for time-critical relay missions.
    // The A* result is still authoritative for all longer or blocked routes.
    const double segmentLength = start.distanceTo(goal);
    if (result.success && segmentLength > 0.0 &&
        std::isfinite(routingWorld_.map.cellSize) &&
        routingWorld_.map.cellSize > 0.0 &&
        segmentLength <= 2.0 * routingWorld_.map.cellSize &&
        hasClearSegment(routingWorld_, start, goal)) {
        result.waypoints = {start, goal};
        return result;
    }
    auto& waypoints = result.waypoints;
    if (waypoints.size() < 3) {
        return result;
    }

    // The engine brakes at each supplied waypoint. Merge only straight runs
    // so it follows the same polyline with stops at turns and the goal.
    std::size_t kept = 1;
    Vec2 incoming = waypoints[1] - waypoints[0];
    for (std::size_t i = 1; i + 1 < waypoints.size(); ++i) {
        const Vec2 outgoing = waypoints[i + 1] - waypoints[i];
        if (!continuesStraight(incoming, outgoing)) {
            waypoints[kept++] = waypoints[i];
        }
        incoming = outgoing;
    }
    waypoints[kept++] = waypoints.back();
    waypoints.resize(kept);
    return result;
}

void NavigationService::onMapChanged(const MapChange& change) {
    if (!replanner_) {
        throw std::logic_error("NavigationService is not configured");
    }

    if (replanner_->onMapChanged(change)) {
        routingWorld_.obstacles = change.obstacles;
        routingWorld_.noFlyZones = change.noFlyZones;
    }
}

std::vector<SteeringCommand> NavigationService::computeSteering(const WorldSnapshot& world, double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Formation steering step must be positive and finite");
    }
    std::vector<SteeringCommand> commands;

    if (!world.running || world.uavs.empty()) {
        return commands;
    }

    WorldSnapshot formationWorld;
    std::vector<FormationTarget> formationTargets;
    const UAVSnapshot* leader = nullptr;

    // Only apply a formation in a configured scenario when the mission
    // destinations can actually fit the chosen formation footprint.
    const bool useFormation = world.formation != FormationType::None &&
        (!replanner_ || missionGoalsSupportFormation(world));
    if (useFormation) {
        for (const auto& uav : world.uavs) {
            if (canReceiveSteering(uav) && !uav.relayAssignedUavId.has_value()) {
                formationWorld.uavs.push_back(uav);
            }
        }

        if (formationWorld.uavs.size() >= 2) {
            const auto first = std::min_element(
                formationWorld.uavs.begin(),
                formationWorld.uavs.end(),
                [](const UAVSnapshot& a, const UAVSnapshot& b) {
                    return a.id < b.id;
                }
            );

            const int leaderId = first->id;

            for (const auto& uav : world.uavs) {
                if (uav.id == leaderId) {
                    leader = &uav;
                    break;
                }
            }

            // Both formations follow the route instead of the leader's temporary
            // avoidance heading. A stored axis avoids 90-degree target jumps at turns.
            Vec2 direction{};
            for (const Vec2& waypoint : first->plannedPath) {
                const Vec2 candidate = waypoint - first->position;
                if (std::isfinite(candidate.x) && std::isfinite(candidate.y) &&
                    candidate.length() > 1e-6) {
                    direction = candidate;
                    break;
                }
            }
            if (direction.length() <= 1e-6) {
                direction = first->target - first->position;
            }
            if (!std::isfinite(direction.x) || !std::isfinite(direction.y) ||
                direction.length() <= 1e-6) {
                direction = {std::cos(first->headingRad), std::sin(first->headingRad)};
            }

            const double desiredHeading = std::atan2(direction.y, direction.x);
            if (!formationHeading_ || formationLeaderId_ != leaderId ||
                previousFormation_ != world.formation) {
                formationHeading_ = desiredHeading;
            } else {
                const double difference = std::remainder(desiredHeading - *formationHeading_, fullCircle);
                const double maxStep = formationSlewRate * dt;
                formationHeading_ = std::remainder(
                    *formationHeading_ + std::clamp(difference, -maxStep, maxStep), fullCircle);
            }
            formationLeaderId_ = leaderId;
            previousFormation_ = world.formation;

            // The real world and the leader's Core heading are never mutated.
            first->headingRad = *formationHeading_;
            const FormationController& controller =
                world.formation == FormationType::Circle ? circleFormation_ : formation_;
            formationTargets = controller.calculateTargets(formationWorld, leaderId, world.formation);
        }
    }

    if (!useFormation || formationTargets.empty()) {
        formationHeading_.reset();
        formationLeaderId_ = -1;
        previousFormation_ = FormationType::None;
    }

    // A faster leader must not outrun the slowest eligible formation member.
    // Keep collision avoidance authoritative for the leader as well.
    double formationCruiseSpeed = 0.0;
    if (leader && formationTargets.size() == formationWorld.uavs.size()) {
        formationCruiseSpeed = leader->maxSpeed;
        for (const auto& member : formationWorld.uavs) {
            formationCruiseSpeed = std::min(formationCruiseSpeed, member.maxSpeed);
        }
    }

    for (const auto& uav : world.uavs) {
        if (!canReceiveSteering(uav) || uav.plannedPath.empty()) {
            continue;
        }

        const Vec2 toWaypoint = uav.plannedPath.front() - uav.position;
        Vec2 preferred = toWaypoint.normalized() * uav.maxSpeed;
        bool formationControl = false;

        if (leader && uav.id == leader->id &&
            formationCruiseSpeed > 0.0 && formationCruiseSpeed < uav.maxSpeed) {
            // Preserve the route direction; only constrain the leader's cruise pace.
            preferred = toWaypoint.normalized() * formationCruiseSpeed;
            const SteeringCommand command = collision_.calculate(uav, world, preferred, dt);
            commands.push_back(command);
            continue;
        }

        if (leader && uav.id != leader->id && !uav.relayAssignedUavId.has_value()) {
            const auto target = std::find_if(
                formationTargets.begin(),
                formationTargets.end(),
                [&uav](const FormationTarget& formationTarget) {
                    return formationTarget.uavId == uav.id;
                }
            );

            if (target != formationTargets.end() &&
                hasClearSegment(world, uav.position, target->position)) {
                const Vec2 error = target->position - uav.position;
                preferred = limitSpeed(leader->velocity + error * formationGain, uav.maxSpeed);
                formationControl = true;
            }
        }

        // Evaluate exactly once per UAV per frame: hysteresis is stateful.
        // Boids remains secondary to collision avoidance.
        const Vec2 adjustment = formationControl ? Vec2{} :
            boids_.calculateAdjustment(uav, world) * boidsWeight;
        const Vec2 blended = limitSpeed(preferred + adjustment, uav.maxSpeed);
        const SteeringCommand command = collision_.calculate(uav, world, blended, dt);
        if (formationControl || command.avoidanceActive) {
            commands.push_back(command);
        }
    }

    return commands;
}

std::vector<CommStatusUpdate> NavigationService::analyzeConnections(const WorldSnapshot& world) {
    return communications_.analyzeConnections(world);
}

std::vector<RelayAssignment> NavigationService::assignRelayTargets(const WorldSnapshot& world) {
    return relay_.assignTargets(world);
}
