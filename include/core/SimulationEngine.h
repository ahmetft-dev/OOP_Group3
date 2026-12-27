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
    // Apply a current result only while the UAV can accept a route.
    bool applyPathResult(int plannedMapRevision, const UAVSnapshot& plannedUav, const PathResult& result);
    void applyCommStatusUpdates(const std::vector<CommStatusUpdate>& updates);
    void applyRelayAssignments(const std::vector<RelayAssignment>& assignments);
    void addThreat(const ThreatZone& threat);
    // Preflight for interactive obstacle / no-fly edits. Scenario events may
    // still impose an authoritative closure through addObstacle/addNoFlyZone.
    std::optional<std::string> zoneEditIssue(const ZoneSpec& zone) const;
    void addObstacle(const ZoneSpec& obstacle);
    void addNoFlyZone(const ZoneSpec& zone);
    void changeFormation(FormationType formation);

    WorldSnapshot getSnapshot() const;

private:
    friend struct CoreFlightProbe;

    struct ActiveRelayAssignment {
        int assignedUavId;
        Vec2 missionTarget;
    };

    struct PreparedPath {
        std::vector<Vec2> waypoints;
        std::string failureReason;
    };

    struct ReturnPlan {
        Vec2 origin;
        PreparedPath path;
    };

    struct RuntimeUav {
        std::unique_ptr<UAV> uav;
        bool needsPath = true;
        std::optional<ActiveRelayAssignment> relayAssignment = std::nullopt;
        std::optional<PreparedPath> pendingMissionPath = std::nullopt;
        std::optional<ReturnPlan> returnPlan = std::nullopt;
        std::optional<ReturnEnergyEstimate> returnEnergy = std::nullopt;
        std::optional<std::string> routeIssue = std::nullopt;
        double blockedSeconds = 0.0;
        bool retryingBlockedRoute = false;
        unsigned blockedRetries = 0;
        bool pendingSafetyStop = false;
    };

    RuntimeUav& findUav(int uavId);
    static void updateTarget(RuntimeUav& aircraft, Vec2 target, bool preserveVelocity = false);
    static void setRelayAssignment(RuntimeUav& aircraft, std::optional<ActiveRelayAssignment> assignment) noexcept;
    void beginReturnHome(RuntimeUav& aircraft);
    void checkReturnAfterMovement(RuntimeUav& aircraft);
    void selectInboundFlight();
    void planPendingPaths();
    PreparedPath preparePath(const UAVSnapshot& request, const PathResult& result, bool returningHome) const;
    PreparedPath prepareReplacementPath(const WorldSnapshot& world, const UAVSnapshot& request, const UAV& uav) const;
    void installPath(RuntimeUav& aircraft, PreparedPath path);
    std::optional<ReturnEnergyEstimate> estimateReturnEnergy(const UAV& uav, const std::vector<Vec2>& waypoints) const;
    bool canReuseReturnPlan(const ReturnPlan& plan, const UAV& uav) const;
    void invalidatePlannedPaths(const ZoneSpec* closure = nullptr) noexcept;
    bool allowsMovement(Vec2 from, Vec2 to) const;
    const char* movementBlockReason(Vec2 from, Vec2 to) const;
    bool routeIsClear(Vec2 start, const std::vector<Vec2>& waypoints) const;
    void validateNewZoneId(const std::string& id) const;

    Scenario initialScenario;
    PathPlanner pathPlanner;
    std::vector<RuntimeUav> uavs;
    std::vector<ThreatZone> threats;
    std::vector<ZoneSpec> obstacles;
    std::vector<ZoneSpec> noFlyZones;
    FormationType formation = FormationType::None;
    std::optional<int> inboundId;
    double simTimeSec = 0.0;
    int mapRevision = 0;
    bool running = false;
};

#endif
