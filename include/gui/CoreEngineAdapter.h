#ifndef CORE_ENGIN_ADAPTER
#define CORE_ENGIN_ADAPTER

#include "gui/SimulationTypes.h"
#include "core/SimulationEngine.h"
#include "io/ScenarioManager.h"
#include "navigation/NavigationService.h"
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
    const Scenario& activeScenario() const { return scenario_; }
    bool applyScenario(const Scenario& scenario, QString& errorOut);

    QString lastError() const override;
    bool lastCommandSucceeded() const override;
    void clearLastError() override;

    void start() override;
    void pause() override;
    void reset() override;
    bool isRunning() const override;
    void step(double dt) override;
    GuiWorldSnapshot getSnapshot() const override;

    void setTarget(int uavId, const QPointF& point) override;
    void addThreat(const ZoneSnapshot& zone) override;
    void addNoFlyZone(const ZoneSnapshot& zone) override;
    void addObstacle(const ObstacleSnapshot& obs) override;
    void setFormation(const QString& formation) override;
    bool loadScenario(const QString& filePath, QString& errorOut) override;

    // Telemetry / Replay (Üye 4)
<<<<<<< HEAD
    std::size_t currentReplayIndex() const override;
    std::optional<RecordedFrame> replayFrameAt(std::size_t index) const;
    const TelemetryRecorder& telemetryRecorder() const { return recorder_; }

=======
>>>>>>> origin/main
    std::size_t replayFrameCount() const override;
    bool enterReplayMode() override;
    void exitReplayMode() override;
    bool isInReplayMode() const override;
    bool seekReplay(std::size_t frameIndex) override;
    void playReplay() override;
    void pauseReplay() override;
    bool isReplayPlaying() const override;
    bool stepReplayForward() override;
    bool stepReplayBackward() override;
    bool advanceReplayByElapsed(double elapsedRealSec) override;
    void setReplaySpeed(double speed) override;
    double replaySpeed() const override;
    std::optional<double> replayFrameTimeSec(std::size_t index) const override;
    std::optional<GuiWorldSnapshot> currentReplaySnapshot() const override;

    WorldSnapshot getCoreSnapshot() const;
    std::optional<RecordedFrame> currentReplayFrame() const;

private:
    static Scenario makeDefaultScenario();
    void rebuildEngine();
<<<<<<< HEAD
    bool tryRebuildEngine(const Scenario& targetScenario, QString* errorOut);

    GuiWorldSnapshot convertToGuiSnapshot(const WorldSnapshot& cw, const FormationStatus* formationStatus) const;
=======
    void syncNavigationMap(const WorldSnapshot& world);
    GuiWorldSnapshot convertToGuiSnapshot(const WorldSnapshot& cw) const;
>>>>>>> origin/main
    GuiWorldSnapshot convertFrameToGuiSnapshot(const RecordedFrame& frame) const;

    Scenario scenario_;
    ScenarioManager scenarioManager_;
    NavigationService navigation_;
    std::unique_ptr<SimulationEngine> engine_;
    TelemetryRecorder recorder_;
    ReplayController replayController_;
    int knownRevision_ = 0;
    int nextZoneId_ = 1;
    double replayTimeAccumulator_ = 0.0;

    QString lastError_;
    bool lastCommandSucceeded_ = true;
};

#endif