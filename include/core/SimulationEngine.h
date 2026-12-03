#ifndef SIMULATION_ENGINE_H
#define SIMULATION_ENGINE_H

#include "core/UAV.h"
#include "io/Scenario.h"
#include "navigation/NavigationTypes.h"

#include <memory>
#include <string>
#include <vector>

class SimulationEngine {
public:
    explicit SimulationEngine(const Scenario& scenario);

    void start() noexcept;
    void pause() noexcept;
    void reset();
    bool isRunning() const noexcept;
    void step(double dt);

    void setTarget(int uavId, Vec2 target);
    // A result applies only to the map revision, position, and target used to plan it.
    bool applyPathResult(int plannedMapRevision, const UAVSnapshot& plannedUav, const PathResult& result);
    void addThreat(const ThreatZone& threat);
    void addNoFlyZone(const ZoneSpec& zone);
    void changeFormation(FormationType formation);

    WorldSnapshot getSnapshot() const;

private:
    UAV& findUav(int uavId);
    void invalidatePlannedPaths() noexcept;
    void validateNewZoneId(const std::string& id) const;

    Scenario initialScenario;
    std::vector<std::unique_ptr<UAV>> uavs;
    std::vector<ThreatZone> threats;
    std::vector<ZoneSpec> noFlyZones;
    FormationType formation = FormationType::None;
    double simTimeSec = 0.0;
    int mapRevision = 0;
    bool running = false;
};

#endif
