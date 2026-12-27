#include "navigation/NavigationService.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace {

constexpr double formationGain = 0.6;
// The leader slows as the worst slot error grows, which leaves followers the
// speed reserve to close it. It never stops outright.
constexpr double leaderCrawlShare = 0.15;
constexpr double settledError = 4.0;      // no extra slowdown below this
constexpr double slowdownRange = 16.0;    // error span from cruise to crawl
constexpr double axisHoldError = 20.0;    // wait for followers before turning on
constexpr double slotSpeedShare = 0.8;    // follower speed usable by a turning slot
constexpr double axisLookahead = 40.0;
constexpr double passingDistance = 55.0;  // start going round a member this close
constexpr double passingAngle = 1.2;      // radians, the same side for everyone
constexpr double axisAcceleration = 0.6;  // radians / second^2, no velocity jumps
constexpr double pacedRange = 260.0;      // farther members are still gathering
constexpr double boidsWeight = 0.1;
constexpr double formationSlewRate = 0.65; // radians / second
constexpr double fullCircle = 6.28318530717958647692;
constexpr double holdSeparation = 20.5;
constexpr double holdRadius = 55.0;
// Farther out, a queue can close the way: wait once the approach stops.
constexpr double queueRange = 200.0;
constexpr double queuePatience = 10.0;    // seconds without getting closer
constexpr double approachStep = 2.0;      // counts as getting closer
constexpr double radarMargin = 4.0;
constexpr double radarForecastSeconds = 1.5;
constexpr double hoverBerth = 27.0;  // planning radius around a hovering aircraft

bool passesWithin(const std::vector<Vec2>& route, Vec2 point, double distance) {
    for (std::size_t i = 1; i < route.size(); ++i) {
        const Vec2 leg = route[i] - route[i - 1];
        const Vec2 offset = point - route[i - 1];
        const double squared = leg.x * leg.x + leg.y * leg.y;
        const double t = squared > 0.0
            ? std::clamp((offset.x * leg.x + offset.y * leg.y) / squared, 0.0, 1.0) : 0.0;
        if (point.distanceTo(route[i - 1] + leg * t) < distance) return true;
    }
    return false;
}

template <class T, class = void> struct HasLandedFlag : std::false_type {};
template <class T>
struct HasLandedFlag<T, std::void_t<decltype(std::declval<T>().landedAtBase)>> : std::true_type {};
template <class Snapshot> bool isLanded(const Snapshot& uav) {
    if constexpr (HasLandedFlag<Snapshot>::value) return uav.landedAtBase;
    else return false;
}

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


// Would flying this segment take an aircraft INTO radar it is outside of now?
bool entersThreat(const WorldSnapshot& world, Vec2 start, Vec2 end) {
    return std::any_of(world.threats.begin(), world.threats.end(), [&](const ThreatZone& threat) {
        if (start.distanceTo(threat.center) <= threat.radius) return false;
        return intersectsZone(start, end,
            {"", ZoneShape::Circle, threat.center, 0.0, 0.0, threat.radius});
    });
}

// Radar is costly but passable: a slot inside coverage slides to its edge, so
// an aircraft that is outside now is not dragged in to keep the shape.
Vec2 outsideThreats(const WorldSnapshot& world, Vec2 from, Vec2 slot) {
    for (const auto& threat : world.threats) {
        if (from.distanceTo(threat.center) <= threat.radius) continue;
        const double edge = threat.radius + radarMargin;
        if (slot.distanceTo(threat.center) < edge)
            slot = threat.center + (slot - threat.center).normalized() * edge;
    }
    return slot;
}

// Drop the part of a velocity that would carry the aircraft into coverage.
Vec2 slideAroundThreats(const WorldSnapshot& world, Vec2 from, Vec2 velocity) {
    for (const auto& threat : world.threats) {
        const double distance = from.distanceTo(threat.center);
        if (distance <= threat.radius) continue;
        const Vec2 outward = (from - threat.center).normalized();
        const double inward = -(velocity.x * outward.x + velocity.y * outward.y);
        const double allowed =
            std::max(0.0, distance - threat.radius - radarMargin) / radarForecastSeconds;
        if (inward > allowed) velocity = velocity + outward * (inward - allowed);
    }
    return velocity;
}

// Followers swapping slots meet head on. Turn the closing part of the velocity
// to one side for everyone, so that they circle past each other.
// Not beside radar: going round someone must not swing into coverage.
Vec2 passMembers(const WorldSnapshot& world, const WorldSnapshot& group, int selfId,
                 Vec2 position, Vec2 closing) {
    if (closing.length() <= 1.0) return closing;
    for (const auto& threat : world.threats) {
        if (position.distanceTo(threat.center) < threat.radius + passingDistance) return closing;
    }
    const Vec2 direction = closing.normalized();
    for (const auto& other : group.uavs) {
        if (other.id == selfId) continue;
        const Vec2 offset = other.position - position;
        if (offset.length() > passingDistance ||
            direction.x * offset.x + direction.y * offset.y <= 0.5 * offset.length()) continue;
        const double c = std::cos(passingAngle), s = std::sin(passingAngle);
        return {closing.x * c - closing.y * s, closing.x * s + closing.y * c};
    }
    return closing;
}

// A shared formation leg may be an identical current target OR a sufficiently
// long, parallel route corridor. Do not compare the ultimate mission targets:
// two aircraft can share an eastbound leg and later turn toward different jobs.
// Assigned relays remain visible to collision avoidance, but not grouping.
struct RouteTrace {
    std::vector<Vec2> points;
    double length = 0.0;
};

RouteTrace forwardTrace(const UAVSnapshot& uav) {
    RouteTrace trace;
    trace.points.push_back(uav.position);
    for (const Vec2 p : uav.plannedPath) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return {};
        const double segment = trace.points.back().distanceTo(p);
        if (segment <= 1e-6) continue;
        if (!std::isfinite(segment)) return {};
        trace.length += segment;
        trace.points.push_back(p);
    }
    return trace;
}

Vec2 atDistance(const RouteTrace& trace, double distance) {
    double walked = 0.0;
    for (std::size_t i = 1; i < trace.points.size(); ++i) {
        const Vec2 delta = trace.points[i] - trace.points[i-1];
        const double length = delta.length();
        if (walked + length >= distance) {
            return trace.points[i-1] + delta * ((distance - walked) / length);
        }
        walked += length;
    }
    return trace.points.back();
}

bool corridorCompatible(const UAVSnapshot& a, const UAVSnapshot& b,
                        const RouteTrace& pathA, const RouteTrace& pathB) {
    // Keep the proven Phase 1 rule. Close, shared target legs still group even
    // if the A* approach geometry differs near a waypoint or during a turn.
    constexpr double identicalTargetTolerance = 20.0;
    if (a.target.distanceTo(b.target) <= identicalTargetTolerance) return true;

    // Different final goals need evidence of an actual shared planned LEG:
    // each route must contain at least one intermediate waypoint ahead of its
    // final destination. Two long direct-to-goal rays may look parallel for
    // 160 units even after the shared mission was explicitly released. Those
    // are independent missions, not a formation contract. A missed corridor
    // is safer than accidentally re-forming a released group.
    if (pathA.points.size() < 3 || pathB.points.size() < 3) return false;

    // Given a genuine upcoming leg, require at least 160 units of matched
    // corridor geometry and heading, not a transient common bearing.
    constexpr double corridorLength = 160.0;
    constexpr double lateralDriftTolerance = 25.0;
    constexpr double minHeadingAgreement = 0.94; // about 20 degrees
    if (pathA.length + 1e-6 < corridorLength ||
        pathB.length + 1e-6 < corridorLength) return false;

    const Vec2 initialOffset = a.position - b.position;
    Vec2 previousA = a.position;
    Vec2 previousB = b.position;
    for (const double s : {40.0, 80.0, 120.0, 160.0}) {
        const Vec2 nextA = atDistance(pathA, s);
        const Vec2 nextB = atDistance(pathB, s);
        if (((nextA - nextB) - initialOffset).length() > lateralDriftTolerance)
            return false;
        const Vec2 moveA = nextA - previousA;
        const Vec2 moveB = nextB - previousB;
        const double product = moveA.length() * moveB.length();
        if (product <= 1e-9 ||
            (moveA.x * moveB.x + moveA.y * moveB.y) / product < minHeadingAgreement)
            return false;
        previousA = nextA;
        previousB = nextB;
    }
    return true;
}

std::vector<UAVSnapshot> selectSharedFormationMembers(
    const WorldSnapshot& world, const std::vector<int>& excludedIds) {
    struct Candidate {
        const UAVSnapshot* uav;
        RouteTrace route;
    };
    std::vector<Candidate> eligible;
    for (const auto& uav : world.uavs) {
        if (std::find(excludedIds.begin(), excludedIds.end(), uav.id) != excludedIds.end())
            continue;
        if (!canReceiveSteering(uav) || uav.relayAssignedUavId.has_value() ||
            uav.plannedPath.empty() || !std::isfinite(uav.target.x) ||
            !std::isfinite(uav.target.y)) continue;
        auto trace = forwardTrace(uav);
        if (trace.points.size() > 1) eligible.push_back({&uav, std::move(trace)});
    }
    std::sort(eligible.begin(), eligible.end(),
        [](const Candidate& a, const Candidate& b) { return a.uav->id < b.uav->id; });
    const double gatheringRange = world.formation == FormationType::Circle ? 240.0 : 260.0;

    // Choose the largest mutually compatible group; never connect two aircraft
    // solely because each one happens to be close to a third anchor.
    std::vector<const Candidate*> best;
    for (const auto& seed : eligible) {
        std::vector<const Candidate*> group{&seed};
        for (const auto& c : eligible) {
            if (c.uav->id == seed.uav->id) continue;
            bool compatible = true;
            for (const auto* member : group) {
                if (member->uav->position.distanceTo(c.uav->position) > gatheringRange ||
                    !corridorCompatible(*member->uav, *c.uav, member->route, c.route)) {
                    compatible = false;
                    break;
                }
            }
            if (compatible) group.push_back(&c);
        }
        if (group.size() > best.size()) best = std::move(group);
    }
    if (best.size() < 2) return {};
    std::vector<UAVSnapshot> result;
    result.reserve(best.size());
    for (const auto* item : best) result.push_back(*item->uav);
    return result;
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
    formationTurnRate_ = 0.0;
    formationLeaderId_ = -1;
    previousFormation_ = FormationType::None;
    lastFormationStatus_ = {};
    previousActiveFormationGoals_.clear();
    releasedIndividualGoals_.clear();
    waitingUavIds_.clear();
    approaches_.clear();
    collision_.reset();
    for (const auto& spec : scenario.uavs) {
        collision_.setMotionLimits(spec.id,
            {spec.maxTurnRateRadPerSec, spec.maxAcceleration});
    }
}

PathResult NavigationService::planPath(Vec2 start, Vec2 goal, const std::vector<Vec2>& hovering) {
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
    // A route corner beside a hovering aircraft can never be reached. Replace
    // such a route, but only when a way around actually exists. An aircraft
    // already at either end cannot be routed around.
    std::vector<Vec2> inTheWay;
    for (const Vec2 point : hovering) {
        if (result.success && point.distanceTo(start) > hoverBerth &&
            point.distanceTo(goal) > hoverBerth &&
            passesWithin(result.waypoints, point, holdSeparation))
            inTheWay.push_back(point);
    }
    if (!inTheWay.empty()) {
        std::vector<Vec2> centers;
        for (const Vec2 point : hovering) {
            if (point.distanceTo(start) > hoverBerth && point.distanceTo(goal) > hoverBerth)
                centers.push_back(point);
        }
        auto around = replanner_->planAround(start, goal, centers, hoverBerth);
        if (around.success) result = std::move(around);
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

// Who waits outside an occupied target. Recomputed every step, so the wait ends
// as soon as the target is freed or the mission changes.
void NavigationService::updateWaiting(const WorldSnapshot& world, double dt) {
    waitingUavIds_.clear();
    std::vector<Approach> next;
    for (const auto& uav : world.uavs) {
        if (!canReceiveSteering(uav) || uav.plannedPath.empty()) continue;
        // Another mission ended on this target and is still hovering there.
        const bool occupied = std::any_of(world.uavs.begin(), world.uavs.end(),
            [&uav](const UAVSnapshot& other) {
                return other.id != uav.id && other.flightMode == FlightMode::Completed &&
                       !isLanded(other) && other.position.distanceTo(uav.target) <= holdSeparation;
            });
        if (!occupied) continue;
        const double distance = uav.position.distanceTo(uav.target);
        Approach approach{uav.id, uav.target, distance, 0.0};
        const auto known = std::find_if(approaches_.begin(), approaches_.end(),
            [&uav](const Approach& a) {
                return a.id == uav.id && a.target.distanceTo(uav.target) <= 1e-6;
            });
        if (known != approaches_.end()) {
            approach = *known;
            if (distance < approach.best - approachStep) {
                approach.best = distance;
                approach.stalledSeconds = 0.0;
            } else {
                approach.stalledSeconds += dt;
            }
        }
        if (distance <= holdRadius ||
            (distance <= queueRange && approach.stalledSeconds >= queuePatience))
            waitingUavIds_.push_back(uav.id);
        next.push_back(approach);
    }
    approaches_ = std::move(next);
}

std::vector<SteeringCommand> NavigationService::computeSteering(const WorldSnapshot& world, double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Formation steering step must be positive and finite");
    }
    std::vector<SteeringCommand> commands;
    // Mission release is authoritative: a momentary shared-looking A* grid
    // corridor must not reassemble aircraft just sent to distinct goals.
    // Remember the missions of *actual* previous Circle members. A group with
    // different targets from the outset remains eligible for genuine corridor
    // detection; only a mission reassignment that splits an active group
    // initiates a release lock.
    if (world.running && !world.uavs.empty()) {
        if (world.formation == FormationType::None) {
            previousActiveFormationGoals_.clear();
            releasedIndividualGoals_.clear();
        } else {
            // Re-arm an aircraft when it receives a genuinely new mission,
            // or disappears from the current world (e.g. scenario reset).
            releasedIndividualGoals_.erase(
                std::remove_if(releasedIndividualGoals_.begin(),
                               releasedIndividualGoals_.end(),
                    [&world](const FormationGoal& locked) {
                        const auto it = std::find_if(world.uavs.begin(), world.uavs.end(),
                            [&locked](const UAVSnapshot& u) { return u.id == locked.id; });
                        return it == world.uavs.end() ||
                               it->target.distanceTo(locked.target) > 1e-6;
                    }),
                releasedIndividualGoals_.end());

            if (previousActiveFormationGoals_.size() >= 2) {
                std::vector<const UAVSnapshot*> members;
                bool reassigned = false;
                for (const FormationGoal& previous : previousActiveFormationGoals_) {
                    const auto it = std::find_if(world.uavs.begin(), world.uavs.end(),
                        [&previous](const UAVSnapshot& u) { return u.id == previous.id; });
                    if (it != world.uavs.end()) {
                        members.push_back(&*it);
                        if (it->target.distanceTo(previous.target) > 1e-6)
                            reassigned = true;
                    }
                }
                bool divergentGoals = false;
                for (std::size_t i = 0; i < members.size(); ++i) {
                    for (std::size_t j = i + 1; j < members.size(); ++j) {
                        if (members[i]->target.distanceTo(members[j]->target) > 20.0)
                            divergentGoals = true;
                    }
                }
                // Forget the group only once its missions actually changed: a
                // single tick of avoidance must not erase who was in it.
                if (reassigned && divergentGoals) {
                    for (const UAVSnapshot* member : members) {
                        const auto existing = std::find_if(
                            releasedIndividualGoals_.begin(), releasedIndividualGoals_.end(),
                            [member](const FormationGoal& g) { return g.id == member->id; });
                        if (existing == releasedIndividualGoals_.end())
                            releasedIndividualGoals_.push_back({member->id, member->target});
                    }
                }
                if (reassigned) previousActiveFormationGoals_.clear();
            }
        }
    }
    lastFormationStatus_ = {};
    lastFormationStatus_.selected = world.formation;
    lastFormationStatus_.reason = !world.running ? "Simulation is paused" :
        world.formation == FormationType::None ? "No formation selected" :
        "No eligible shared navigation leg";

    if (!world.running || world.uavs.empty()) {
        return commands;
    }

    // A waiting aircraft neither leads nor follows a formation.
    updateWaiting(world, dt);
    const auto isWaiting = [this](int id) {
        return std::find(waitingUavIds_.begin(), waitingUavIds_.end(), id) !=
               waitingUavIds_.end();
    };

    WorldSnapshot formationWorld;
    std::vector<FormationTarget> formationTargets;
    const UAVSnapshot* leader = nullptr;

    // The runtime can use a selected formation only if two or more aircraft
    // share the current route leg. An active communications relay is never
    // counted in the group, but remains in the collision-avoidance world.
    if (world.formation != FormationType::None) {
        if (replanner_) {
            std::vector<int> excluded = waitingUavIds_;
            for (const FormationGoal& member : releasedIndividualGoals_)
                excluded.push_back(member.id);
            formationWorld.uavs = selectSharedFormationMembers(world, excluded);
        } else {
            // Unconfigured service tests and interactive steering preserve
            // the existing behavior, without forcing mission assumptions.
            for (const auto& uav : world.uavs) {
                if (canReceiveSteering(uav) && !uav.relayAssignedUavId.has_value() &&
                    !isWaiting(uav.id))
                    formationWorld.uavs.push_back(uav);
            }
        }
    }
    const bool useFormation = world.formation != FormationType::None &&
        formationWorld.uavs.size() >= 2;
    // Turn rate of the formation axis and the worst follower slot error: they
    // drive the slot velocity feed-forward and the leader's pace.
    double axisRate = 0.0;
    double formationLag = 0.0;
    if (useFormation) {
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
            // Look a little way down the route: the first grid waypoint may sit
            // just off to one side and would swing the whole formation.
            const RouteTrace axisRoute = forwardTrace(*first);
            Vec2 direction{};
            if (axisRoute.points.size() > 1) {
                direction = atDistance(axisRoute, axisLookahead) - first->position;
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
                formationTurnRate_ = 0.0;
            } else {
                const double difference = std::remainder(desiredHeading - *formationHeading_, fullCircle);
                // The outermost slot sweeps radius * rate on top of the
                // leader's motion, which a follower must be able to fly.
                first->headingRad = *formationHeading_;
                const FormationController& shape =
                    world.formation == FormationType::Circle ? circleFormation_ : formation_;
                double radius = 0.0;
                double slowest = first->maxSpeed;
                double lag = 0.0;
                for (const auto& slot : shape.calculateTargets(formationWorld, leaderId, world.formation)) {
                    radius = std::max(radius, slot.position.distanceTo(first->position));
                    for (const auto& member : formationWorld.uavs) {
                        if (member.id != slot.uavId) continue;
                        slowest = std::min(slowest, member.maxSpeed);
                        if (member.position.distanceTo(first->position) <= pacedRange &&
                            hasClearSegment(world, member.position, slot.position))
                            lag = std::max(lag, member.position.distanceTo(slot.position));
                    }
                }
                const double feasibleRate = radius > 0.0
                    ? slotSpeedShare * slowest / radius : formationSlewRate;
                const double rate = lag > axisHoldError ? 0.0 : std::min(formationSlewRate, feasibleRate);
                // Ramp the turn in and out so slot velocities stay continuous.
                const double wanted = std::copysign(std::min(rate,
                    std::sqrt(2.0 * axisAcceleration * std::abs(difference))), difference);
                formationTurnRate_ += std::clamp(wanted - formationTurnRate_,
                    -axisAcceleration * dt, axisAcceleration * dt);
                double step = formationTurnRate_ * dt;
                if (std::abs(step) >= std::abs(difference) && step * difference >= 0.0)
                    step = difference;
                axisRate = step / dt;
                formationHeading_ = std::remainder(*formationHeading_ + step, fullCircle);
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
        formationTurnRate_ = 0.0;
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
        for (const auto& slot : formationTargets) {
            for (const auto& member : formationWorld.uavs) {
                if (member.id != slot.uavId || member.id == leader->id ||
                    member.position.distanceTo(leader->position) > pacedRange) continue;
                const Vec2 flown = outsideThreats(world, member.position, slot.position);
                // A follower that is mostly ahead of its slot gains nothing
                // from a slower leader: the leader has to come to it.
                const Vec2 error = flown - member.position;
                const double ahead = -(error.x * std::cos(*formationHeading_) +
                                       error.y * std::sin(*formationHeading_));
                if (ahead < 0.7 * error.length() &&
                    hasClearSegment(world, member.position, flown))
                    formationLag = std::max(formationLag, error.length());
            }
        }
        const double pace =
            1.0 - std::max(0.0, formationLag - settledError) / slowdownRange;
        formationCruiseSpeed *= std::max(leaderCrawlShare, pace);
    }

    // Gather every intent first; traffic is then resolved in one pass so that
    // no UAV assumes another will keep a velocity it is about to change.
    std::vector<SteeringIntent> intents;
    std::vector<int> formationIds;
    for (const auto& uav : world.uavs) {
        if (!canReceiveSteering(uav) || uav.plannedPath.empty()) {
            continue;
        }

        const Vec2 toWaypoint = uav.plannedPath.front() - uav.position;
        SteeringIntent intent;
        intent.uavId = uav.id;
        intent.preferredVelocity = toWaypoint.normalized() * uav.maxSpeed;

        if (leader && uav.id == leader->id &&
            formationCruiseSpeed > 0.0 && formationCruiseSpeed < uav.maxSpeed) {
            // Preserve the route direction; only constrain the leader's cruise pace.
            intent.preferredVelocity = toWaypoint.normalized() * formationCruiseSpeed;
            intent.alwaysCommand = true;
            intent.paced = true;
        } else if (leader && uav.id != leader->id && !uav.relayAssignedUavId.has_value()) {
            const auto target = std::find_if(
                formationTargets.begin(),
                formationTargets.end(),
                [&uav](const FormationTarget& formationTarget) {
                    return formationTarget.uavId == uav.id;
                }
            );

            if (target != formationTargets.end()) {
                // The slot itself moves: with the leader, and around it in a turn.
                const Vec2 offset = target->position - leader->position;
                const Vec2 slotVelocity =
                    leader->velocity + Vec2{-offset.y, offset.x} * axisRate;
                const Vec2 slot = outsideThreats(world, uav.position, target->position);
                if (hasClearSegment(world, uav.position, slot) &&
                    !entersThreat(world, uav.position, slot)) {
                    intent.preferredVelocity = limitSpeed(slideAroundThreats(
                        world, uav.position,
                        slotVelocity + passMembers(world, formationWorld, uav.id, uav.position,
                            (slot - uav.position) * formationGain)), uav.maxSpeed);
                    intent.alwaysCommand = true;
                    formationIds.push_back(uav.id);
                }
            }
        }

        if (isWaiting(uav.id)) {
            intent.preferredVelocity = {};
            intent.holding = true;
            intent.alwaysCommand = true;
        }

        // Boids remains secondary to collision avoidance.
        intent.adjustment = boids_.calculateAdjustment(uav, world) * boidsWeight;
        intents.push_back(intent);
    }

    commands = collision_.resolve(world, intents, dt);

    std::vector<int> activeFormationFollowers;
    for (const auto& command : commands) {
        if (!command.avoidanceActive &&
            std::find(formationIds.begin(), formationIds.end(), command.uavId) != formationIds.end() &&
            !isWaiting(command.uavId))
            activeFormationFollowers.push_back(command.uavId);
    }
    std::sort(activeFormationFollowers.begin(), activeFormationFollowers.end());

    if (!activeFormationFollowers.empty() && leader) {
        lastFormationStatus_.applied = world.formation;
        lastFormationStatus_.members.push_back(leader->id);
        for (const int id : activeFormationFollowers)
            lastFormationStatus_.members.push_back(id);
        lastFormationStatus_.reason = "Active shared-route formation";
        lastFormationStatus_.axisHeadingRad = formationHeading_;
    } else if (useFormation) {
        lastFormationStatus_.reason = "No unobstructed follower formation command";
    }
    // Keep the precise last ACTIVE formation membership, rather than the
    // world-wide selected Circle mode or eligible candidate IDs. These
    // reference missions will be compared at the next simulation tick.
    if (lastFormationStatus_.applied != FormationType::None) {
        // Remember the whole group, including a follower avoiding right now.
        previousActiveFormationGoals_.clear();
        std::vector<int> group{formationIds};
        group.push_back(leader->id);
        for (const int id : group) {
            const auto member = std::find_if(world.uavs.begin(), world.uavs.end(),
                [id](const UAVSnapshot& u) { return u.id == id; });
            if (member != world.uavs.end())
                previousActiveFormationGoals_.push_back({id, member->target});
        }
    }
    if (lastFormationStatus_.applied == FormationType::None &&
        !releasedIndividualGoals_.empty() && world.formation != FormationType::None) {
        lastFormationStatus_.reason = "Released to independent mission targets";
    }
    return commands;
}

std::vector<CommStatusUpdate> NavigationService::analyzeConnections(const WorldSnapshot& world) {
    return communications_.analyzeConnections(world);
}

std::vector<RelayAssignment> NavigationService::assignRelayTargets(const WorldSnapshot& world) {
    return relay_.assignTargets(world);
}
