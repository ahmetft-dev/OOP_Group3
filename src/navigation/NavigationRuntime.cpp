#include "navigation/NavigationRuntime.h"

#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace {

// Scenarios without the data module's mission events have nothing to apply.
template <class T, class = void> struct HasMissionEvents : std::false_type {};
template <class T>
struct HasMissionEvents<T, std::void_t<decltype(std::declval<T>().missionEvents)>>
    : std::true_type {};

[[maybe_unused]] bool acceptsNewMission(const WorldSnapshot& world, int uavId) {
    for (const auto& uav : world.uavs) {
        if (uav.id == uavId) {
            // Core refuses targets for an aircraft reserved for its return.
            return uav.flightMode != FlightMode::ReturningHome &&
                   uav.flightMode != FlightMode::Emergency;
        }
    }
    return false;
}

template <class T, class = void> struct HasLanded : std::false_type {};
template <class T>
struct HasLanded<T, std::void_t<decltype(std::declval<T>().landedAtBase)>> : std::true_type {};

// Finished aircraft stay airborne where they are unless Core reports a landing.
template <class Snapshot>
std::vector<Vec2> hoveringAround(const Snapshot& world, int selfId) {
    std::vector<Vec2> points;
    for (const auto& uav : world.uavs) {
        if (uav.id == selfId || uav.flightMode != FlightMode::Completed) continue;
        using Uav = std::decay_t<decltype(uav)>;
        if constexpr (HasLanded<Uav>::value) {
            if (uav.landedAtBase) continue;
        }
        points.push_back(uav.position);
    }
    return points;
}

template <class S, class Runtime>
void applyReadyEvents(const S& scenario, Runtime& runtime, std::size_t& next) {
    if constexpr (HasMissionEvents<S>::value) {
        while (next < scenario.missionEvents.size()) {
            const auto& event = scenario.missionEvents[next];
            const WorldSnapshot world = runtime.getSnapshot();
            using Axis = std::decay_t<decltype(event.when.axis)>;
            bool ready = false;
            for (const auto& uav : world.uavs) {
                if (uav.id == event.when.uavId) {
                    const double value = event.when.axis == Axis::X
                        ? uav.position.x : uav.position.y;
                    ready = value >= event.when.atLeast;
                }
            }
            if (!ready) {
                return;
            }
            ++next;
            for (const auto& update : event.targets) {
                if (acceptsNewMission(world, update.uavId)) {
                    runtime.setTarget(update.uavId, update.target);
                }
            }
        }
    }
}

} // namespace

NavigationRuntime::NavigationRuntime(const Scenario& scenario)
    : initialScenario_(scenario),
      navigation_(),
      engine_(scenario, [this](const WorldSnapshot& world, const UAVSnapshot& uav) {
          synchronizeMap(world);
          return navigation_.planPath(uav.position, uav.target, hoveringAround(world, uav.id));
      }) {
    navigation_.configureFromScenario(initialScenario_);
}

void NavigationRuntime::start() noexcept {
    engine_.start();
}

void NavigationRuntime::pause() noexcept {
    engine_.pause();
}

void NavigationRuntime::reset() {
    navigation_.configureFromScenario(initialScenario_);
    engine_.reset();
    knownMapRevision_ = 0;
    nextMissionEvent_ = 0;
}

bool NavigationRuntime::isRunning() const noexcept {
    return engine_.isRunning();
}

WorldSnapshot NavigationRuntime::getSnapshot() const {
    return engine_.getSnapshot();
}

const FormationStatus& NavigationRuntime::formationStatus() const noexcept {
    return navigation_.lastFormationStatus();
}

void NavigationRuntime::setTarget(int uavId, Vec2 target) {
    engine_.setTarget(uavId, target);
}

void NavigationRuntime::addThreat(const ThreatZone& threat) {
    engine_.addThreat(threat);
}

void NavigationRuntime::addObstacle(const ZoneSpec& obstacle) {
    engine_.addObstacle(obstacle);
}

void NavigationRuntime::addNoFlyZone(const ZoneSpec& zone) {
    engine_.addNoFlyZone(zone);
}

void NavigationRuntime::changeFormation(FormationType formation) {
    engine_.changeFormation(formation);
}

void NavigationRuntime::synchronizeMap(const WorldSnapshot& world) {
    // Implementation for synchronizing the map
    if(world.mapRevision <= knownMapRevision_) {
        return;
    }

    MapChange change;
    change.mapRevision = world.mapRevision;
    change.threats = world.threats;
    change.obstacles = world.obstacles;
    change.noFlyZones = world.noFlyZones;
    
    navigation_.onMapChanged(change);
    knownMapRevision_ = world.mapRevision;
}

void NavigationRuntime::applyMissionEvents() {
    applyReadyEvents(initialScenario_, *this, nextMissionEvent_);
}

void NavigationRuntime::step(double dt) {
    if(!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Invalid simulation time step");
    }
    if (!engine_.isRunning()) {
        return;
    }

    synchronizeMap(engine_.getSnapshot());
    applyMissionEvents();
    const WorldSnapshot before = engine_.getSnapshot();

    const auto connections = navigation_.analyzeConnections(before);
    engine_.applyCommStatusUpdates(connections);

    const auto assignments = navigation_.assignRelayTargets(engine_.getSnapshot());
    engine_.applyRelayAssignments(assignments);

    const auto steering = navigation_.computeSteering(engine_.getSnapshot(), dt);
    engine_.step(dt, steering);

    const WorldSnapshot after = engine_.getSnapshot();
    engine_.applyCommStatusUpdates(navigation_.analyzeConnections(after));
}
