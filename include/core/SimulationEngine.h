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
    void step(double dt, const std::vector<SteeringCommand>& steeringCommands);

    void setTarget(int uavId, Vec2 target);
    // A result applies only to the map revision, position, and target used to plan it.
    bool applyPathResult(int plannedMapRevision, const UAVSnapshot& plannedUav, const PathResult& result);
    void applyCommStatusUpdates(const std::vector<CommStatusUpdate>& updates);
    void applyRelayAssignments(const std::vector<RelayAssignment>& assignments);
    void addThreat(const ThreatZone& threat);
    void addNoFlyZone(const ZoneSpec& zone);
    void changeFormation(FormationType formation);

    WorldSnapshot getSnapshot() const;

private:
    struct ActiveRelayAssignment {
        int assignedUavId;
        Vec2 missionTarget;
    };

    struct RuntimeUav {
        std::unique_ptr<UAV> uav;
        bool needsPath = true;
        bool batteryReturnOrdered = false;
        std::optional<ActiveRelayAssignment> relayAssignment = std::nullopt;
    };

    RuntimeUav& findUav(int uavId);
    static void updateTarget(RuntimeUav& aircraft, Vec2 target);
    static bool shouldReturnHome(const RuntimeUav& aircraft);
    bool hasReturnedHome(const RuntimeUav& aircraft) const;
    void beginReturnHome(RuntimeUav& aircraft);
    void planPendingPaths();
    static void installPath(RuntimeUav& aircraft, std::optional<std::vector<Vec2>> path);
    void invalidatePlannedPaths() noexcept;
    bool allowsMovement(Vec2 from, Vec2 to) const;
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
