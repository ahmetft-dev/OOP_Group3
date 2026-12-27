#ifndef CORE_ENGIN_ADAPTER
#define CORE_ENGIN_ADAPTER


#include "gui/SimulationTypes.h"
#include "io/ScenarioManager.h"
#include "navigation/NavigationRuntime.h"
#include "telemetry/ReplayController.h"
#include "telemetry/TelemetryRecorder.h"

#include <cstddef>
#include <memory>
#include <optional>

class CoreEngineAdapter : public ISimulationEngine {
public:
    CoreEngineAdapter();
    explicit CoreEngineAdapter(const Scenario& scenario);

    QString currentFormation() const;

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

    // Telemetry / Replay (Üye 4)

    std::size_t currentReplayIndex() const override;
    std::optional<RecordedFrame> replayFrameAt(std::size_t index) const;
    const TelemetryRecorder& telemetryRecorder() const { return recorder_; }

    std::size_t replayFrameCount() const override;
    bool enterReplayMode() override;
    void exitReplayMode() override;
    bool isInReplayMode() const override;
    bool seekReplay(std::size_t frameIndex) override;
    std::optional<GuiWorldSnapshot> currentReplaySnapshot() const override;

    // TelemetryTableModel ve ChartDashboard için ham core verileri
    WorldSnapshot getCoreSnapshot() const;
    std::optional<RecordedFrame> currentReplayFrame() const;

private:
    static Scenario makeDefaultScenario();
    void rebuildEngine();
    
    GuiWorldSnapshot convertToGuiSnapshot(const WorldSnapshot& cw, const FormationStatus* formationStatus) const;
    GuiWorldSnapshot convertFrameToGuiSnapshot(const RecordedFrame& frame) const;

    Scenario scenario_;
    ScenarioManager scenarioManager_;
    std::unique_ptr<NavigationRuntime> runtime_;
    TelemetryRecorder recorder_;
    ReplayController replayController_;
    int nextZoneId_ = 1;
};

#endif