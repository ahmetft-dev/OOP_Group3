#include "core/SimulationEngine.h"

#include "core/CargoUAV.h"
#include "core/ReconUAV.h"
#include "core/RelayUAV.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace {

constexpr double pathEndpointTolerance = 1e-9;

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
        if (!uavIds.insert(spec.id).second) {
            throw std::invalid_argument("Duplicate UAV ID: " + std::to_string(spec.id));
        }
        if (!isOnMap(spec.position, map) || !isOnMap(spec.target, map)) {
            throw std::invalid_argument("UAV position and target must be inside the map.");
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

} // namespace

SimulationEngine::SimulationEngine(const Scenario& scenario)
    : initialScenario(scenario) {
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
    std::vector<std::unique_ptr<UAV>> initialUavs;
    initialUavs.reserve(initialScenario.uavs.size());
    for (const UAVSpec& spec : initialScenario.uavs) {
        initialUavs.push_back(createUav(spec));
    }
    auto initialThreats = initialScenario.radarZones;
    auto initialNoFlyZones = initialScenario.noFlyZones;

    uavs.swap(initialUavs);
    threats.swap(initialThreats);
    noFlyZones.swap(initialNoFlyZones);
    formation = initialScenario.formation;
    simTimeSec = 0.0;
    mapRevision = 0;
    running = false;
}

bool SimulationEngine::isRunning() const noexcept {
    return running;
}

void SimulationEngine::step(double dt) {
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

    for (const auto& uav : uavs) {
        uav->updateAlongPath(dt);
    }
    simTimeSec = nextTime;
}

void SimulationEngine::setTarget(int uavId, Vec2 target) {
    UAV& uav = findUav(uavId);
    if (!isOnMap(target, initialScenario.map)) {
        throw std::invalid_argument("UAV target must be inside the map.");
    }
    uav.setTarget(target);
}

bool SimulationEngine::applyPathResult(int plannedMapRevision, const UAVSnapshot& plannedUav, const PathResult& result) {
    UAV& uav = findUav(plannedUav.id);
    if (plannedMapRevision != mapRevision ||
        !samePoint(plannedUav.position, uav.getPosition()) ||
        !samePoint(plannedUav.target, uav.getTarget())) {
        return false;
    }

    if (!result.success) {
        if (!result.waypoints.empty() || result.reason.empty()) {
            throw std::invalid_argument("A failed path must provide a reason and no waypoints.");
        }
        uav.clearPlannedPath();
        return true;
    }

    const Vec2 target = uav.getTarget();
    if (!result.reason.empty() || result.waypoints.empty() ||
        !samePoint(result.waypoints.front(), uav.getPosition()) ||
        !(result.waypoints.back().distanceTo(target) <= pathEndpointTolerance)) {
        throw std::invalid_argument("A successful path must include its start and goal.");
    }

    std::vector<Vec2> remaining(result.waypoints.begin() + 1, result.waypoints.end());
    if (!remaining.empty()) {
        remaining.back() = target;
    } else if (!samePoint(uav.getPosition(), target)) {
        remaining.push_back(target);
    }
    for (const Vec2 waypoint : remaining) {
        if (!isOnMap(waypoint, initialScenario.map)) {
            throw std::invalid_argument("Path waypoints must be inside the map.");
        }
    }

    uav.setPlannedPath(std::move(remaining));
    return true;
}

UAV& SimulationEngine::findUav(int uavId) {
    const auto uav = std::find_if(uavs.begin(), uavs.end(), [uavId](const auto& candidate) {
        return candidate->getId() == uavId;
    });
    if (uav == uavs.end()) {
        throw std::out_of_range("Unknown UAV ID: " + std::to_string(uavId));
    }
    return **uav;
}

void SimulationEngine::addThreat(const ThreatZone& threat) {
    validateThreat(threat, initialScenario.map);
    validateNewZoneId(threat.id);
    const int revision = nextMapRevision(mapRevision);
    threats.push_back(threat);
    mapRevision = revision;
    invalidatePlannedPaths();
}

void SimulationEngine::addNoFlyZone(const ZoneSpec& zone) {
    validateZone(zone, initialScenario.map);
    validateNewZoneId(zone.id);
    const int revision = nextMapRevision(mapRevision);
    noFlyZones.push_back(zone);
    mapRevision = revision;
    invalidatePlannedPaths();
}

void SimulationEngine::invalidatePlannedPaths() noexcept {
    for (const auto& uav : uavs) {
        uav->clearPlannedPath();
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
    snapshot.obstacles = initialScenario.obstacles;
    snapshot.noFlyZones = noFlyZones;
    snapshot.formation = formation;
    snapshot.running = running;
    snapshot.uavs.reserve(uavs.size());
    for (const auto& uav : uavs) {
        snapshot.uavs.push_back(uav->getSnapshot());
    }
    return snapshot;
}

void SimulationEngine::validateNewZoneId(const std::string& id) const {
    const auto matches = [&id](const auto& zone) { return zone.id == id; };
    if (id.empty() ||
        std::any_of(initialScenario.obstacles.begin(), initialScenario.obstacles.end(), matches) ||
        std::any_of(threats.begin(), threats.end(), matches) ||
        std::any_of(noFlyZones.begin(), noFlyZones.end(), matches)) {
        throw std::invalid_argument("Zone IDs must be non-empty and unique.");
    }
}
