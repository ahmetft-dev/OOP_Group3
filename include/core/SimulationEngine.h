#ifndef SIMULATION_ENGINE_H
#define SIMULATION_ENGINE_H

#include "core/UAV.h"
#include "io/Scenario.h"
#include "navigation/NavigationTypes.h"

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

class SimulationEngine {
public:
    using PathPlanner = std::function<PathResult(const WorldSnapshot&, const UAVSnapshot&)>;

    explicit SimulationEngine(const Scenario& scenario);
    SimulationEngine(const Scenario& scenario, PathPlanner planner);

    void start() noexcept;
    void pause() noexcept;
    void reset();
    bool isRunning() const noexcept;
    void step(double dt);

    void setTarget(int uavId, Vec2 target);
    // A result applies only to the map revision, position, and target used to plan it.
    bool applyPathResult(int plannedMapRevision, const UAVSnapshot& plannedUav, const PathResult& result);
    void applyCommStatusUpdates(const std::vector<CommStatusUpdate>& updates);
    void addThreat(const ThreatZone& threat);
    void addNoFlyZone(const ZoneSpec& zone);
    void changeFormation(FormationType formation);

    WorldSnapshot getSnapshot() const;

private:
    struct RuntimeUav {
        std::unique_ptr<UAV> uav;
        bool needsPath = true;
        bool batteryReturnOrdered = false;
    };

    RuntimeUav& findUav(int uavId);
    static bool shouldReturnHome(const RuntimeUav& aircraft);
    bool hasReturnedHome(const RuntimeUav& aircraft) const;
    void beginReturnHome(RuntimeUav& aircraft);
    void planPendingPaths();
    static void installPath(RuntimeUav& aircraft, std::optional<std::vector<Vec2>> path);
    void invalidatePlannedPaths() noexcept;
    void validateNewZoneId(const std::string& id) const;

    Scenario initialScenario;
    PathPlanner pathPlanner;
    std::vector<RuntimeUav> uavs;
    std::vector<ThreatZone> threats;
    std::vector<ZoneSpec> noFlyZones;
    FormationType formation = FormationType::None;
    double simTimeSec = 0.0;
    int mapRevision = 0;
    bool running = false;
};

#endif
