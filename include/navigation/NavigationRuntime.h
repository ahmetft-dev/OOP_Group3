#ifndef NAVIGATION_RUNTIME_H
#define NAVIGATION_RUNTIME_H

#include "core/SimulationEngine.h"
#include "navigation/NavigationService.h"

#include <cstddef>

class NavigationRuntime {
public: 
    explicit NavigationRuntime(const Scenario& scenario);

    NavigationRuntime(const NavigationRuntime&) = delete;
    NavigationRuntime& operator=(const NavigationRuntime&) = delete;
    NavigationRuntime(NavigationRuntime&&) = delete;
    NavigationRuntime& operator=(NavigationRuntime&&) = delete;

    void start() noexcept;
    void pause() noexcept;
    void reset();
    void step(double dt);

    bool isRunning() const noexcept;
    WorldSnapshot getSnapshot() const;
    const FormationStatus& formationStatus() const noexcept;
    // Role arrival, delivered service and own-mission completion, per relay.
    RelayReport relayReport() const { return navigation_.relayReport(engine_.getSnapshot()); }
    const std::vector<int>& waitingUavIds() const noexcept { return navigation_.waitingUavIds(); }
    const std::vector<WaitingReason>& waitingReasons() const noexcept {
        return navigation_.waitingReasons();
    }

    void setTarget(int uavId, Vec2 target);
    void addThreat(const ThreatZone& threat);
    void addObstacle(const ZoneSpec& obstacle);
    void addNoFlyZone(const ZoneSpec& zone);
    void changeFormation(FormationType formation);

private:
    void synchronizeMap(const WorldSnapshot& world);
    // Applies the scenario's one-shot mission events, strictly in list order.
    void applyMissionEvents();

    Scenario initialScenario_;
    NavigationService navigation_;
    SimulationEngine engine_;
    int knownMapRevision_ = 0;
    std::size_t nextMissionEvent_ = 0;
};

#endif
