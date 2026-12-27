#include "core/SimulationEngine.h"

#include "core/CargoUAV.h"
#include "core/ReconUAV.h"
#include "core/RelayUAV.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace {

constexpr double pathEndpointTolerance = 1e-9;
constexpr unsigned maxBlockedRetries = 3;

bool samePoint(Vec2 a, Vec2 b) {
    return a.x == b.x && a.y == b.y;
}

bool isPositiveFinite(double value) {
    return std::isfinite(value) && value > 0.0;
}

bool isOnMap(Vec2 point, const MapSpec& map) {
    // The upper bounds match the half-open navigation grid.
    return point.x >= 0.0 && point.x < map.width &&
           point.y >= 0.0 && point.y < map.height;
}

bool intersectsZone(Vec2 from, Vec2 to, const ZoneSpec& zone) {
    const Vec2 delta = to - from;
    if (zone.shape == ZoneShape::Circle) {
        const double length = delta.length();
        if (length == 0.0) {
            return from.distanceTo(zone.position) <= zone.radius;
        }
        const Vec2 direction{delta.x / length, delta.y / length};
        const Vec2 toCenter = zone.position - from;
        const double projection = toCenter.x * direction.x + toCenter.y * direction.y;
        const Vec2 closest = from + direction * std::clamp(projection, 0.0, length);
        return closest.distanceTo(zone.position) <= zone.radius;
    }

    double enter = 0.0;
    double leave = 1.0;
    const auto overlapsAxis = [&enter, &leave](double start, double movement, double low, double high) {
        if (movement == 0.0) {
            return start >= low && start <= high;
        }
        const double first = (low - start) / movement;
        const double second = (high - start) / movement;
        enter = std::max(enter, std::min(first, second));
        leave = std::min(leave, std::max(first, second));
        return enter <= leave;
    };
    return overlapsAxis(from.x, delta.x, zone.position.x, zone.position.x + zone.width) &&
           overlapsAxis(from.y, delta.y, zone.position.y, zone.position.y + zone.height);
}

void validateFormation(FormationType formation) {
    switch (formation) {
        case FormationType::None:
        case FormationType::V:
        case FormationType::Circle:
            return;
    }
    throw std::invalid_argument("Unknown formation type.");
}

void validateZone(const ZoneSpec& zone, const MapSpec& map) {
    if (!isOnMap(zone.position, map)) {
        throw std::invalid_argument("Zone position must be inside the map.");
    }
    switch (zone.shape) {
        case ZoneShape::Rectangle:
            if (isPositiveFinite(zone.width) && isPositiveFinite(zone.height)) {
                return;
            }
            throw std::invalid_argument("Rectangle dimensions must be finite and positive.");
        case ZoneShape::Circle:
            if (isPositiveFinite(zone.radius)) {
                return;
            }
            throw std::invalid_argument("Circle radius must be finite and positive.");
    }
    throw std::invalid_argument("Unknown zone shape.");
}

void validateThreat(const ThreatZone& threat, const MapSpec& map) {
    if (!isOnMap(threat.center, map) || !isPositiveFinite(threat.radius) ||
        !std::isfinite(threat.cost) || threat.cost < 0.0) {
        throw std::invalid_argument("Invalid threat center, radius, or traversal cost.");
    }
}

void validateScenario(const Scenario& scenario) {
    const MapSpec& map = scenario.map;
    if (!isPositiveFinite(map.width) || !isPositiveFinite(map.height) ||
        !isPositiveFinite(map.cellSize)) {
        throw std::invalid_argument("Map dimensions and cell size must be finite and positive.");
    }
    if (!isOnMap(scenario.base.position, map) || !std::isfinite(scenario.base.commRange) ||
        scenario.base.commRange < 0.0) {
        throw std::invalid_argument("Invalid base position or communication range.");
    }
    validateFormation(scenario.formation);

    std::unordered_set<int> uavIds;
    for (const UAVSpec& spec : scenario.uavs) {
        if (spec.id <= 0) {
            throw std::invalid_argument("UAV IDs must be positive.");
        }
        if (!uavIds.insert(spec.id).second) {
            throw std::invalid_argument("Duplicate UAV ID: " + std::to_string(spec.id));
        }
        if (!isOnMap(spec.position, map) || !isOnMap(spec.target, map)) {
            throw std::invalid_argument("UAV position and target must be inside the map.");
        }
        if (spec.type == UAVType::Recon && std::any_of(spec.patrolWaypoints.begin(), spec.patrolWaypoints.end(),
            [&map](Vec2 waypoint) { return !isOnMap(waypoint, map); })) {
            throw std::invalid_argument("Recon patrol waypoints must be inside the map.");
        }
    }

    std::unordered_set<std::string> zoneIds;
    const auto registerZone = [&zoneIds](const std::string& id) {
        if (id.empty() || !zoneIds.insert(id).second) {
            throw std::invalid_argument("Zone IDs must be non-empty and unique.");
        }
    };
    for (const auto* zones : {&scenario.obstacles, &scenario.noFlyZones}) {
        for (const ZoneSpec& zone : *zones) {
            validateZone(zone, map);
            registerZone(zone.id);
        }
    }
    for (const ThreatZone& threat : scenario.radarZones) {
        validateThreat(threat, map);
        registerZone(threat.id);
    }
}

std::unique_ptr<UAV> createUav(const UAVSpec& spec) {
    switch (spec.type) {
        case UAVType::Recon:
            return std::make_unique<ReconUAV>(spec);
        case UAVType::Cargo:
            return std::make_unique<CargoUAV>(spec);
        case UAVType::Relay:
            return std::make_unique<RelayUAV>(spec);
    }
    throw std::invalid_argument("Unknown UAV type for ID: " + std::to_string(spec.id));
}

int nextMapRevision(int current) {
    if (current == std::numeric_limits<int>::max()) {
        throw std::overflow_error("Map revision limit reached.");
    }
    return current + 1;
}

std::optional<std::vector<Vec2>> prepareWaypoints(
    const UAVSnapshot& request, const PathResult& result, const MapSpec& map) {
    if (!result.success) {
        if (!result.waypoints.empty() || result.reason.empty()) {
            throw std::invalid_argument("A failed path must provide a reason and no waypoints.");
        }
        return std::nullopt;
    }

    if (!result.reason.empty() || result.waypoints.empty() ||
        !samePoint(result.waypoints.front(), request.position) ||
        !(result.waypoints.back().distanceTo(request.target) <= pathEndpointTolerance)) {
        throw std::invalid_argument("A successful path must include its start and goal.");
    }

    std::vector<Vec2> remaining(result.waypoints.begin() + 1, result.waypoints.end());
    if (!remaining.empty()) {
        remaining.back() = request.target;
    } else if (!samePoint(request.position, request.target)) {
        remaining.push_back(request.target);
    }
    Vec2 previous = request.position;
    for (const Vec2 waypoint : remaining) {
        if (!isOnMap(waypoint, map) || !std::isfinite(previous.distanceTo(waypoint))) {
            throw std::invalid_argument("Path waypoints must be inside the map with finite segment lengths.");
        }
        previous = waypoint;
    }
    return remaining;
}

} // namespace

SimulationEngine::SimulationEngine(const Scenario& scenario)
    : SimulationEngine(scenario, {}) {}

SimulationEngine::SimulationEngine(const Scenario& scenario, PathPlanner planner)
    : initialScenario(scenario), pathPlanner(std::move(planner)) {
    validateScenario(initialScenario);
    reset();
}

void SimulationEngine::start() noexcept {
    running = true;
}

void SimulationEngine::pause() noexcept {
    running = false;
}

void SimulationEngine::reset() {
    std::vector<RuntimeUav> initialUavs;
    initialUavs.reserve(initialScenario.uavs.size());
    for (const UAVSpec& spec : initialScenario.uavs) {
        initialUavs.push_back({createUav(spec)});
    }
    auto initialThreats = initialScenario.radarZones;
    auto initialObstacles = initialScenario.obstacles;
    auto initialNoFlyZones = initialScenario.noFlyZones;

    uavs.swap(initialUavs);
    threats.swap(initialThreats);
    obstacles.swap(initialObstacles);
    noFlyZones.swap(initialNoFlyZones);
    formation = initialScenario.formation;
    inboundId.reset();
    simTimeSec = 0.0;
    mapRevision = 0;
    running = false;
}

bool SimulationEngine::isRunning() const noexcept {
    return running;
}

// One base point, no separate runways. Admit a return while it is still
// stationary, never by stopping an aircraft already on final approach.
void SimulationEngine::selectInboundFlight() {
    const UAV* closest = nullptr;
    const Vec2 base = initialScenario.base.position;
    for (const auto& aircraft : uavs) {
        const auto& uav = *aircraft.uav;
        if (uav.getFlightMode() != FlightMode::ReturningHome || !uav.hasPlannedRoute()) {
            continue;
        }
        if (inboundId == uav.getId()) {
            return;
        }
        if (!closest || uav.getPosition().distanceTo(base) < closest->getPosition().distanceTo(base)) {
            closest = &uav;
        }
    }
    inboundId = closest ? std::optional<int>{closest->getId()} : std::nullopt;
}

void SimulationEngine::step(double dt) {
    step(dt, {});
}

void SimulationEngine::step(double dt, const std::vector<SteeringCommand>& steeringCommands) {
    if (!isPositiveFinite(dt)) {
        throw std::invalid_argument("Simulation time step must be finite and positive.");
    }
    if (!running) {
        return;
    }

    const double nextTime = simTimeSec + dt;
    if (!std::isfinite(nextTime)) {
        throw std::overflow_error("Simulation time limit reached.");
    }

    std::unordered_map<int, const SteeringCommand*> commandsById;
    std::unordered_set<int> sharedTargets;
    commandsById.reserve(steeringCommands.size());
    for (const SteeringCommand& command : steeringCommands) {
        const auto& aircraft = findUav(command.uavId);
        // Shared missions use the waypoint sequence for coordination. Check
        // before moving anyone so patrol changes cannot affect this tick.
        if (command.avoidanceActive && std::any_of(uavs.begin(), uavs.end(), [&](const RuntimeUav& other) {
                return &other != &aircraft && samePoint(other.uav->getTarget(), aircraft.uav->getTarget());
            })) {
            sharedTargets.insert(command.uavId);
        }
        if (!std::isfinite(command.desiredVelocity.length())) {
            throw std::invalid_argument("Steering velocity must have a finite magnitude.");
        }
        if (!commandsById.emplace(command.uavId, &command).second) {
            throw std::invalid_argument("Duplicate steering command for UAV ID: " + std::to_string(command.uavId));
        }
    }

    planPendingPaths();
    selectInboundFlight();
    for (auto& aircraft : uavs) {
        UAV& uav = *aircraft.uav;
        if (inboundId && uav.getId() != *inboundId && uav.getFlightMode() == FlightMode::ReturningHome &&
            uav.hasPlannedRoute()) {
            // Return orders start at rest. Hovering still consumes energy.
            uav.update(dt);
            if (aircraft.returnEnergy && !uav.hasEnergyForReturn(*aircraft.returnEnergy)) {
                uav.enterEmergency("Insufficient energy to return after waiting for landing clearance.");
                aircraft.returnEnergy.reset();
            }
            continue;
        }
        const auto command = commandsById.find(uav.getId());
        const char* rejected = nullptr;
        const UAV::MovementCheck movementCheck = [this, &rejected](Vec2 from, Vec2 to) {
            if (const char* reason = movementBlockReason(from, to)) {
                rejected = reason;
                return false;
            }
            return true;
        };
        // A failed replan clears the old route. Keep braking on the last
        // heading until stationary unless a new steering request takes over.
        const SteeringCommand brake{uav.getId(), {}, false};
        const SteeringCommand* steering = command == commandsById.end() ? nullptr : command->second;
        // A new route can be clear from rest while the old momentum would
        // still carry the aircraft through an imposed closure.
        const bool safetyStop = std::exchange(aircraft.pendingSafetyStop, false) &&
            uav.acceptsRoute() && !uav.hasReturnOrder();
        if (safetyStop) {
            uav.setVelocity({});
            steering = &brake;
        } else if (!steering && aircraft.routeIssue && !uav.hasPlannedRoute() && !uav.hasReturnOrder()) {
            steering = &brake;
        }
        const Vec2 origin = uav.getPosition();
        uav.stepFlight(dt, steering, movementCheck, sharedTargets.count(uav.getId()) != 0);
        if (!samePoint(origin, uav.getPosition())) {
            aircraft.blockedRetries = 0;
        }
        if (safetyStop) {
            std::string reason = "Safety stop: new restricted area intersects the braking path.";
            if (aircraft.routeIssue) reason += " " + *aircraft.routeIssue;
            aircraft.routeIssue = std::move(reason);
            if (uav.hasPlannedRoute()) aircraft.blockedSeconds = dt;
        } else if (uav.wasMovementBlocked() && rejected) {
            aircraft.routeIssue = rejected;
            aircraft.blockedSeconds += dt;
            if (pathPlanner && uav.hasPlannedRoute() && uav.acceptsRoute() &&
                aircraft.blockedRetries < maxBlockedRetries && aircraft.blockedSeconds >= 0.5) {
                ++aircraft.blockedRetries;
                aircraft.needsPath = true;
                aircraft.retryingBlockedRoute = true;
                aircraft.blockedSeconds = 0.0;
            }
        } else if (aircraft.blockedSeconds > 0.0) {
            aircraft.blockedSeconds = 0.0;
            aircraft.routeIssue.reset();
        }
        checkReturnAfterMovement(aircraft);
        if (uav.advanceMission()) {
            aircraft.blockedRetries = 0;
            aircraft.needsPath = true;
        }
        if (aircraft.relayAssignment && uav.getFlightMode() == FlightMode::Emergency) {
            setRelayAssignment(aircraft, std::nullopt);
            uav.clearPlannedPath();
            aircraft.needsPath = false;
        }
    }
    simTimeSec = nextTime;
}

bool SimulationEngine::allowsMovement(Vec2 from, Vec2 to) const {
    return movementBlockReason(from, to) == nullptr;
}

const char* SimulationEngine::movementBlockReason(Vec2 from, Vec2 to) const {
    if (!isOnMap(to, initialScenario.map) || !std::isfinite(from.distanceTo(to))) {
        return "Movement blocked by the map boundary.";
    }
    if (samePoint(from, to)) {
        return nullptr;
    }
    const auto intersects = [from, to](const ZoneSpec& zone) { return intersectsZone(from, to, zone); };
    if (std::any_of(obstacles.begin(), obstacles.end(), intersects)) {
        return "Movement blocked by a physical obstacle.";
    }
    if (std::any_of(noFlyZones.begin(), noFlyZones.end(), intersects)) {
        return "Movement blocked by a no-fly zone.";
    }
    return nullptr;
}

bool SimulationEngine::routeIsClear(Vec2 start, const std::vector<Vec2>& waypoints) const {
    for (const Vec2 waypoint : waypoints) {
        if (!allowsMovement(start, waypoint)) {
            return false;
        }
        start = waypoint;
    }
    return true;
}

void SimulationEngine::setTarget(int uavId, Vec2 target) {
    RuntimeUav& aircraft = findUav(uavId);
    if (!isOnMap(target, initialScenario.map)) {
        throw std::invalid_argument("UAV target must be inside the map.");
    }
    const auto& uav = *aircraft.uav;
    auto request = uav.getSnapshot();
    if (!samePoint(target, uav.getTarget()) && (!uav.acceptsRoute() || uav.hasReturnOrder())) {
        throw std::logic_error("Cannot replace an emergency or return order.");
    }
    if (pathPlanner && !samePoint(target, uav.getTarget()) &&
        (request.speed > 0.0 || simTimeSec > 0.0 || aircraft.pendingMissionPath || uav.hasPlannedRoute())) {
        // Plan a new mission from the end of the braking run. Otherwise
        // grid routing may send the aircraft back to a cell it just left.
        const Vec2 transition = uav.transitionWaypoint();
        if (request.speed > 0.0 && transition.distanceTo(request.position) < target.distanceTo(request.position) &&
            allowsMovement(request.position, transition)) {
            request.position = transition;
            request.velocity = {};
            request.speed = 0.0;
        }
        request.target = target;
        request.plannedPath.clear();
        auto route = prepareReplacementPath(getSnapshot(), request, uav);
        if (!route.failureReason.empty()) {
            aircraft.routeIssue = std::move(route.failureReason);
            return;
        }
        if (!samePoint(request.position, uav.getPosition())) {
            route.waypoints.insert(route.waypoints.begin(), request.position);
        }
        updateTarget(aircraft, target, true);
        aircraft.pendingMissionPath = std::move(route);
    } else {
        updateTarget(aircraft, target);
    }
    setRelayAssignment(aircraft, std::nullopt);
}

void SimulationEngine::updateTarget(RuntimeUav& aircraft, Vec2 target, bool preserveVelocity) {
    if (!samePoint(aircraft.uav->getTarget(), target)) {
        aircraft.uav->setTarget(target, preserveVelocity);
        aircraft.needsPath = aircraft.uav->acceptsRoute();
        aircraft.pendingMissionPath.reset();
        aircraft.routeIssue.reset();
        aircraft.blockedSeconds = 0.0;
        aircraft.retryingBlockedRoute = false;
        aircraft.blockedRetries = 0;
    }
}

void SimulationEngine::setRelayAssignment(RuntimeUav& aircraft,
                                          std::optional<ActiveRelayAssignment> assignment) noexcept {
    if (aircraft.relayAssignment.has_value() != assignment.has_value()) {
        // Only Relay aircraft can have an assignment after batch validation.
        auto& relay = static_cast<RelayUAV&>(*aircraft.uav);
        relay.setRelayAssignmentActive(assignment.has_value());
        aircraft.returnEnergy.reset();
    }
    aircraft.relayAssignment = assignment;
}

bool SimulationEngine::applyPathResult(int plannedMapRevision, const UAVSnapshot& plannedUav, const PathResult& result) {
    RuntimeUav& aircraft = findUav(plannedUav.id);
    const UAV& uav = *aircraft.uav;
    if (!uav.acceptsRoute() || plannedMapRevision != mapRevision ||
        !samePoint(plannedUav.position, uav.getPosition()) ||
        !samePoint(plannedUav.target, uav.getTarget())) {
        return false;
    }

    auto path = preparePath(plannedUav, result, uav.hasReturnOrder());
    if (result.success && !uav.hasReturnOrder() && (uav.hasPlannedRoute() || aircraft.pendingMissionPath)) {
        if (!routeIsClear(uav.getPosition(), path.waypoints)) {
            aircraft.routeIssue = "Replacement route crosses an obstacle or no-fly zone.";
            return false;
        }
        // An external result has no planner callback to correct a short
        // approach. Reject it before discarding the active mission.
        if (!uav.canCarryVelocityInto(path.waypoints)) {
            const auto stop = uav.brakingPosition();
            if (!allowsMovement(uav.getPosition(), stop) || !routeIsClear(stop, path.waypoints)) {
                aircraft.routeIssue = "Cannot brake and join the replacement route safely.";
                return false;
            }
        }
    }
    installPath(aircraft, std::move(path));
    return true;
}

void SimulationEngine::applyCommStatusUpdates(const std::vector<CommStatusUpdate>& updates) {
    std::unordered_set<int> updatedIds;
    std::vector<std::pair<UAV*, CommStatus>> pending;
    updatedIds.reserve(updates.size());
    pending.reserve(updates.size());

    for (const CommStatusUpdate& update : updates) {
        if (!updatedIds.insert(update.uavId).second) {
            throw std::invalid_argument("Duplicate communication update for UAV ID: " + std::to_string(update.uavId));
        }
        switch (update.status) {
            case CommStatus::Connected:
            case CommStatus::Relayed:
            case CommStatus::Disconnected:
                break;
            default:
                throw std::invalid_argument("Unknown communication status for UAV ID: " + std::to_string(update.uavId));
        }
        pending.emplace_back(findUav(update.uavId).uav.get(), update.status);
    }

    for (const auto& [uav, status] : pending) {
        uav->setCommStatus(status);
    }
}

void SimulationEngine::applyRelayAssignments(const std::vector<RelayAssignment>& assignments) {
    std::unordered_set<int> relayIds;
    std::vector<RuntimeUav*> relays;
    relayIds.reserve(assignments.size());
    relays.reserve(assignments.size());

    for (const RelayAssignment& assignment : assignments) {
        if (!relayIds.insert(assignment.relayUavId).second) {
            throw std::invalid_argument("Duplicate relay assignment for UAV ID: " + std::to_string(assignment.relayUavId));
        }
        RuntimeUav& relay = findUav(assignment.relayUavId);
        if (relay.uav->getType() != UAVType::Relay) {
            throw std::invalid_argument("Only a Relay UAV can receive a relay assignment.");
        }
        if (assignment.target.has_value() != assignment.assignedUavId.has_value()) {
            throw std::invalid_argument("A relay assignment requires both a target and a UAV ID.");
        }
        if (assignment.target) {
            if (*assignment.assignedUavId == assignment.relayUavId ||
                !isOnMap(*assignment.target, initialScenario.map)) {
                throw std::invalid_argument("Invalid relay target or assigned UAV ID.");
            }
            findUav(*assignment.assignedUavId);
            if (relay.uav->hasReturnOrder() || relay.uav->needsBatteryReturn() ||
                relay.uav->getFlightMode() == FlightMode::Emergency) {
                throw std::logic_error("The Relay UAV has insufficient battery for a relay assignment.");
            }
        }
        relays.push_back(&relay);
    }

    // Validate replacements before changing any Relay's current mission or speed.
    std::vector<std::optional<PreparedPath>> routes(assignments.size());
    if (pathPlanner && !assignments.empty()) {
        const WorldSnapshot world = getSnapshot();
        for (std::size_t i = 0; i < assignments.size(); ++i) {
            const RuntimeUav& relay = *relays[i];
            auto target = assignments[i].target;
            if (!target && relay.relayAssignment) {
                target = relay.relayAssignment->missionTarget;
            }
            if (!target || samePoint(*target, relay.uav->getTarget())) {
                continue;
            }
            auto request = relay.uav->getSnapshot();
            request.target = *target;
            request.plannedPath.clear();
            routes[i] = prepareReplacementPath(world, request, *relay.uav);
        }
    }

    for (std::size_t i = 0; i < assignments.size(); ++i) {
        const RelayAssignment& assignment = assignments[i];
        RuntimeUav& relay = *relays[i];
        const auto& route = routes[i];
        if (route && !route->failureReason.empty()) {
            relay.routeIssue = route->failureReason;
            continue;
        }
        const bool carryVelocity = route.has_value();
        if (assignment.target) {
            const Vec2 missionTarget = relay.relayAssignment
                ? relay.relayAssignment->missionTarget : relay.uav->getTarget();
            updateTarget(relay, *assignment.target, carryVelocity);
            setRelayAssignment(relay, ActiveRelayAssignment{*assignment.assignedUavId, missionTarget});
        } else if (relay.relayAssignment) {
            updateTarget(relay, relay.relayAssignment->missionTarget, carryVelocity);
            setRelayAssignment(relay, std::nullopt);
        }
        if (routes[i]) {
            // Steering still sees no waypoints for the new target until step().
            relay.pendingMissionPath = std::move(routes[i]);
        }
    }
}

void SimulationEngine::planPendingPaths() {
    if (!pathPlanner && std::none_of(uavs.begin(), uavs.end(), [](const RuntimeUav& aircraft) {
        return aircraft.uav->needsBatteryReturn();
    })) {
        return;
    }

    std::optional<WorldSnapshot> world;
    const auto plannerWorld = [this, &world]() -> const WorldSnapshot& {
        if (!world) {
            world = getSnapshot();
        }
        return *world;
    };
    const auto plan = [this, &plannerWorld](const UAVSnapshot& request, bool returningHome) {
        return preparePath(request, pathPlanner(plannerWorld(), request), returningHome);
    };
    const auto planHome = [this, &plan](const UAV& uav) {
        UAVSnapshot request = uav.getSnapshot();
        request.target = initialScenario.base.position;
        request.flightMode = uav.previewReturnHome(request.target);
        request.plannedPath.clear();
        request.velocity = {};
        request.speed = 0.0;
        return plan(request, true);
    };

    struct PendingPath {
        RuntimeUav& aircraft;
        bool divertHome = false;
        std::optional<ReturnPlan> newReturnPlan = std::nullopt;
        std::optional<ReturnEnergyEstimate> returnEnergy = std::nullopt;
        std::optional<PreparedPath> path = std::nullopt;
    };
    std::vector<PendingPath> pending;
    pending.reserve(uavs.size());
    for (std::size_t i = 0; i < uavs.size(); ++i) {
        auto& aircraft = uavs[i];
        const UAV& uav = *aircraft.uav;
        if (!uav.acceptsRoute()) {
            continue;
        }

        if (uav.hasReturnOrder()) {
            if (pathPlanner && aircraft.needsPath) {
                pending.push_back({aircraft, false, std::nullopt, std::nullopt, planHome(uav)});
            }
            continue;
        }

        auto& next = pending.emplace_back(PendingPath{aircraft});
        const PreparedPath* returnPath = nullptr;
        if (samePoint(uav.getPosition(), initialScenario.base.position)) {
            next.returnEnergy = uav.estimateReturnEnergy({});
        } else if (pathPlanner) {
            const auto& cached = aircraft.returnPlan;
            if (cached && canReuseReturnPlan(*cached, uav)) {
                returnPath = &cached->path;
            } else {
                next.newReturnPlan = ReturnPlan{uav.getPosition(), planHome(uav)};
                returnPath = &next.newReturnPlan->path;
            }
            if (returnPath->failureReason.empty()) {
                next.returnEnergy = estimateReturnEnergy(uav, returnPath->waypoints);
            }
            if (cached && returnPath == &cached->path && !samePoint(cached->origin, uav.getPosition()) &&
                next.returnEnergy && !uav.hasEnergyForReturn(*next.returnEnergy)) {
                // A rebased route can be longer. Check from the exact position before rejecting it.
                next.newReturnPlan = ReturnPlan{uav.getPosition(), planHome(uav)};
                returnPath = &next.newReturnPlan->path;
                next.returnEnergy = returnPath->failureReason.empty() ?
                    estimateReturnEnergy(uav, returnPath->waypoints) : std::nullopt;
            }
        }

        next.divertHome = uav.needsBatteryReturn(next.returnEnergy);
        if (next.divertHome && returnPath) {
            next.path = *returnPath;
        } else if (!next.divertHome && pathPlanner && aircraft.needsPath) {
            if (aircraft.pendingMissionPath) {
                next.path = aircraft.pendingMissionPath;
            } else if (aircraft.relayAssignment || aircraft.retryingBlockedRoute) {
                const auto& worldForPlan = plannerWorld();
                next.path = prepareReplacementPath(worldForPlan, worldForPlan.uavs[i], uav);
            } else {
                next.path = plan(plannerWorld().uavs[i], false);
            }
        }
    }

    // Commit estimates and routes only after all planner responses have been validated.
    for (auto& next : pending) {
        auto& aircraft = next.aircraft;
        if (!aircraft.uav->hasReturnOrder()) {
            if (next.newReturnPlan) {
                aircraft.returnPlan = std::move(next.newReturnPlan);
            }
            aircraft.returnEnergy = next.returnEnergy;
        }
        if (next.divertHome) {
            beginReturnHome(aircraft);
        }
        if (next.path) {
            installPath(aircraft, std::move(*next.path));
        }
    }
}

bool SimulationEngine::canReuseReturnPlan(const ReturnPlan& plan, const UAV& uav) const {
    const double distance = plan.origin.distanceTo(uav.getPosition());
    if (distance == 0.0) {
        return true;
    }
    if (distance >= initialScenario.map.cellSize) {
        return false;
    }
    if (!plan.path.failureReason.empty()) {
        return !uav.needsBatteryReturn();
    }
    return !plan.path.waypoints.empty() && allowsMovement(uav.getPosition(), plan.path.waypoints.front());
}

void SimulationEngine::beginReturnHome(RuntimeUav& aircraft) {
    aircraft.uav->orderReturnHome(initialScenario.base.position);
    setRelayAssignment(aircraft, std::nullopt);
    aircraft.pendingMissionPath.reset();
    aircraft.needsPath = aircraft.uav->acceptsRoute();
    aircraft.returnPlan.reset();
    if (!aircraft.needsPath) {
        aircraft.returnEnergy = aircraft.uav->estimateReturnEnergy({});
    }
}

void SimulationEngine::checkReturnAfterMovement(RuntimeUav& aircraft) {
    const UAV& uav = *aircraft.uav;
    if (!uav.acceptsRoute() || uav.hasReturnOrder()) {
        return;
    }
    if (samePoint(uav.getPosition(), initialScenario.base.position)) {
        aircraft.returnEnergy = uav.estimateReturnEnergy({});
    } else if (const auto& cached = aircraft.returnPlan;
               cached && cached->path.failureReason.empty() && canReuseReturnPlan(*cached, uav)) {
        aircraft.returnEnergy = estimateReturnEnergy(uav, cached->path.waypoints);
    } else {
        aircraft.returnEnergy.reset();
    }
    if (uav.needsBatteryReturn(aircraft.returnEnergy)) {
        beginReturnHome(aircraft);
    }
}

SimulationEngine::PreparedPath SimulationEngine::preparePath(const UAVSnapshot& request,
                                                            const PathResult& result,
                                                            bool returningHome) const {
    auto waypoints = prepareWaypoints(request, result, initialScenario.map);
    if (!waypoints) {
        return {{}, result.reason};
    }
    if (returningHome && !routeIsClear(request.position, *waypoints)) {
        return {{}, "Return route crosses an obstacle or no-fly zone."};
    }
    return {std::move(*waypoints), {}};
}

SimulationEngine::PreparedPath SimulationEngine::prepareReplacementPath(
    const WorldSnapshot& world, const UAVSnapshot& request, const UAV& uav) const {
    const auto plan = [&](const UAVSnapshot& start) -> PreparedPath {
        auto route = preparePath(start, pathPlanner(world, start), false);
        if (route.failureReason.empty() && !routeIsClear(start.position, route.waypoints)) {
            return {{}, "Replacement route crosses an obstacle or no-fly zone."};
        }
        return route;
    };
    auto route = plan(request);
    if (route.failureReason.empty() && samePoint(request.position, uav.getPosition()) &&
        !route.waypoints.empty() && !uav.canCarryVelocityInto(route.waypoints)) {
        const Vec2 stop = uav.brakingPosition();
        const auto first = std::find_if(route.waypoints.begin(), route.waypoints.end(),
            [&](Vec2 p) { return !samePoint(request.position, p); });
        if (first == route.waypoints.end()) {
            return route;
        }
        if (!allowsMovement(request.position, stop) || !allowsMovement(stop, *first)) {
            return {{}, "Cannot brake and join the replacement route safely."};
        }
        // A grid corner on the braking segment would be reached before
        // the relay can slow down. Plan beyond it instead of snapping to it.
        const double room = request.position.distanceTo(*first);
        const double braking = request.position.distanceTo(stop);
        if (!samePoint(*first, request.target) && room < braking &&
            room + first->distanceTo(stop) <= braking + pathEndpointTolerance) {
            auto projected = request;
            const Vec2 transition = uav.transitionWaypoint();
            projected.position = allowsMovement(request.position, transition) ? transition : stop;
            projected.velocity = {};
            projected.speed = 0.0;
            route = plan(projected);
            if (route.failureReason.empty()) {
                route.waypoints.insert(route.waypoints.begin(), projected.position);
            }
        }
    }
    return route;
}

void SimulationEngine::installPath(RuntimeUav& aircraft, PreparedPath path) {
    auto& uav = *aircraft.uav;
    const bool retryingBlockedRoute = std::exchange(aircraft.retryingBlockedRoute, false);
    aircraft.needsPath = false;
    aircraft.pendingMissionPath.reset();
    aircraft.blockedSeconds = 0.0;
    aircraft.routeIssue.reset();
    if (!path.failureReason.empty()) {
        if (uav.hasReturnOrder()) {
            aircraft.returnEnergy.reset();
            uav.enterEmergency(std::move(path.failureReason));
        } else {
            aircraft.routeIssue = std::move(path.failureReason);
            // The failed recovery may have started from a blocked steering request
            // while the original route was still usable.
            if (!retryingBlockedRoute) {
                // A newly inserted zone can also cover the aircraft itself.
                uav.clearPlannedPath(allowsMovement(uav.getPosition(), uav.brakingPosition()));
            }
        }
        return;
    }

    if (uav.hasReturnOrder()) {
        aircraft.returnEnergy = estimateReturnEnergy(uav, path.waypoints);
        if (!aircraft.returnEnergy) {
            uav.enterEmergency("Return route cannot be flown with the current motion limits.");
            return;
        }
        if (!uav.hasEnergyForReturn(*aircraft.returnEnergy)) {
            uav.enterEmergency("Insufficient battery energy to follow the return route.");
            return;
        }
    }
    uav.setPlannedPath(std::move(path.waypoints));
}

std::optional<ReturnEnergyEstimate> SimulationEngine::estimateReturnEnergy(
    const UAV& uav, const std::vector<Vec2>& waypoints) const {
    return uav.estimateReturnEnergy(waypoints, [this](Vec2 from, Vec2 to) { return allowsMovement(from, to); });
}

SimulationEngine::RuntimeUav& SimulationEngine::findUav(int uavId) {
    const auto uav = std::find_if(uavs.begin(), uavs.end(), [uavId](const RuntimeUav& candidate) {
        return candidate.uav->getId() == uavId;
    });
    if (uav == uavs.end()) {
        throw std::out_of_range("Unknown UAV ID: " + std::to_string(uavId));
    }
    return *uav;
}

void SimulationEngine::addThreat(const ThreatZone& threat) {
    validateThreat(threat, initialScenario.map);
    validateNewZoneId(threat.id);
    const int revision = nextMapRevision(mapRevision);
    threats.push_back(threat);
    mapRevision = revision;
    invalidatePlannedPaths();
}

std::optional<std::string> SimulationEngine::zoneEditIssue(const ZoneSpec& zone) const {
    try {
        validateZone(zone, initialScenario.map);
        validateNewZoneId(zone.id);
    } catch (const std::invalid_argument& error) {
        return error.what();
    }
    const auto base = initialScenario.base.position;
    if (intersectsZone(base, base, zone)) {
        return "The zone would close the return base.";
    }
    for (const auto& aircraft : uavs) {
        const auto& uav = *aircraft.uav;
        if (intersectsZone(uav.getPosition(), uav.brakingPosition(), zone)) {
            return "The zone would cover UAV " + std::to_string(uav.getId()) + " or its braking path.";
        }
    }
    return std::nullopt;
}

void SimulationEngine::addObstacle(const ZoneSpec& obstacle) {
    validateZone(obstacle, initialScenario.map);
    validateNewZoneId(obstacle.id);
    const int revision = nextMapRevision(mapRevision);
    obstacles.push_back(obstacle);
    mapRevision = revision;
    invalidatePlannedPaths(&obstacles.back());
}

void SimulationEngine::addNoFlyZone(const ZoneSpec& zone) {
    validateZone(zone, initialScenario.map);
    validateNewZoneId(zone.id);
    const int revision = nextMapRevision(mapRevision);
    noFlyZones.push_back(zone);
    mapRevision = revision;
    invalidatePlannedPaths(&noFlyZones.back());
}

void SimulationEngine::invalidatePlannedPaths(const ZoneSpec* closure) noexcept {
    for (auto& aircraft : uavs) {
        if (closure) {
            const auto origin = aircraft.uav->getPosition();
            const auto stop = aircraft.uav->brakingPosition();
            if (!samePoint(origin, stop) && intersectsZone(origin, stop, *closure)) {
                aircraft.pendingSafetyStop = true;
            }
        }
        aircraft.retryingBlockedRoute = false;
        aircraft.blockedRetries = 0;
        aircraft.blockedSeconds = 0.0;
        aircraft.routeIssue.reset();
        aircraft.pendingMissionPath.reset();
        aircraft.uav->clearPlannedPath(pathPlanner && !aircraft.uav->hasReturnOrder());
        aircraft.needsPath = aircraft.uav->acceptsRoute();
        aircraft.returnPlan.reset();
        if (aircraft.needsPath) {
            aircraft.returnEnergy.reset();
        }
    }
}

void SimulationEngine::changeFormation(FormationType newFormation) {
    validateFormation(newFormation);
    formation = newFormation;
}

WorldSnapshot SimulationEngine::getSnapshot() const {
    WorldSnapshot snapshot;
    snapshot.simTimeSec = simTimeSec;
    snapshot.mapRevision = mapRevision;
    snapshot.map = initialScenario.map;
    snapshot.base = initialScenario.base;
    snapshot.threats = threats;
    snapshot.obstacles = obstacles;
    snapshot.noFlyZones = noFlyZones;
    snapshot.formation = formation;
    snapshot.running = running;
    snapshot.uavs.reserve(uavs.size());
    for (const auto& aircraft : uavs) {
        UAVSnapshot state = aircraft.uav->getSnapshot();
        state.returnEnergy = aircraft.returnEnergy;
        state.routeIssue = aircraft.routeIssue;
        if (state.flightMode == FlightMode::ReturningHome && !state.plannedPath.empty() &&
            inboundId && state.id != *inboundId && !state.routeIssue) {
            state.routeIssue = "Waiting for landing clearance.";
        }
        if (aircraft.relayAssignment) {
            state.relayAssignedUavId = aircraft.relayAssignment->assignedUavId;
        }
        snapshot.uavs.push_back(std::move(state));
    }
    return snapshot;
}

void SimulationEngine::validateNewZoneId(const std::string& id) const {
    const auto matches = [&id](const auto& zone) { return zone.id == id; };
    if (id.empty() ||
        std::any_of(obstacles.begin(), obstacles.end(), matches) ||
        std::any_of(threats.begin(), threats.end(), matches) ||
        std::any_of(noFlyZones.begin(), noFlyZones.end(), matches)) {
        throw std::invalid_argument("Zone IDs must be non-empty and unique.");
    }
}
