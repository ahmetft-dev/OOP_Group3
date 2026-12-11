#pragma once


#include "gui/SimulationTypes.h"
#include "core/SimulationEngine.h"
#include "navigation/NavigationService.h"

#include <memory>

class CoreEngineAdapter : public ISimulationEngine {
public:
    CoreEngineAdapter();
    explicit CoreEngineAdapter(const Scenario& scenario);

    void start() override;
    void pause() override;
    void reset() override;
    bool isRunning() const override;
    void step(double dt) override;
    GuiWorldSnapshot getSnapshot() const override;

    void setTarget(int uavId, const QPointF& point) override;
    void addThreat(const ZoneSnapshot& zone) override;
    void addNoFlyZone(const ZoneSnapshot& zone) override;
    void setFormation(const QString& formation) override;
    bool loadScenario(const QString& filePath, QString& errorOut) override;

private:
    static Scenario makeDefaultScenario();
    void rebuildEngine();
    void syncNavigationMap(const WorldSnapshot& world);

    Scenario scenario_;
    NavigationService navigation_;
    std::unique_ptr<SimulationEngine> engine_;
    int knownRevision_ = 0;
    int nextZoneId_ = 1;
};