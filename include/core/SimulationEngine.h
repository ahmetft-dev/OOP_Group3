#ifndef SIMULATION_ENGINE_H
#define SIMULATION_ENGINE_H

#include "core/UAV.h"
#include "io/Scenario.h"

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
    void addThreat(const ThreatZone& threat);
    void addNoFlyZone(const ZoneSpec& zone);
    void changeFormation(FormationType formation);

    WorldSnapshot getSnapshot() const;

private:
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
