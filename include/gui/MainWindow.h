#ifndef AEROGRID_MAINWINDOW_H
#define AEROGRID_MAINWINDOW_H

#include <QMainWindow>
#include <QSizeF>
#include <QSlider>
#include <QStandardItemModel>
#include <QTableView>
#include <QTimer>

#include "gui/ControlPanelDock.h"
#include "gui/RadarSweepWidget.h"
#include "gui/SimulationTypes.h"
#include "gui/TacticalMapScene.h"
#include "gui/TacticalMapView.h"

#ifdef AEROGRID_HAS_TELEMETRY_QT
#include "telemetry/ChartDashboard.h"
#include "telemetry/TelemetryTableModel.h"
#endif
<<<<<<< HEAD

class CoreEngineAdapter;
class QComboBox;
class QLabel;
class QPushButton;
=======
>>>>>>> origin/main

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    void bindEngine(ISimulationEngine* engine);
    void refreshSnapshot();

private slots:
    void onAddUav();
    void onSimulationTick();
    void onLoadJson();
    void onReplaySliderChanged(int index);

private:
<<<<<<< HEAD
    void rebuildChartUpToFrame(const CoreEngineAdapter* adapter, std::size_t targetIdx);
    void selectUavUnified(int uavId);
    void resetUiStateForNewRun();
    bool hasZoneOverlapWithUav(const ZoneSnapshot& zone, QString& warningOut) const;
    bool hasObstacleOverlapWarning(const ObstacleSnapshot& obs, QString& warningOut) const;

=======
>>>>>>> origin/main
    void applyDarkTheme();
    void setupUi();
    void renderSnapshot(const GuiWorldSnapshot& s);
    void syncReplayControls();
    void updateTelemetryFallback(const GuiWorldSnapshot& s);

    ISimulationEngine* engine_ = nullptr;
    QTimer simTimer_;
    int selectedUavId_ = -1;
    bool wasInReplayMode_ = false;
    bool stepErrorReported_ = false;
    std::optional<std::size_t> lastChartReplayIndex_;
    double lastLiveChartTimestamp_ = -1.0;
    QSizeF lastMapSize_;

    TacticalMapScene* mapScene_ = nullptr;
    TacticalMapView* mapView_ = nullptr;
    RadarSweepWidget* radarWidget_ = nullptr;
    ControlPanelDock* controlPanel_ = nullptr;
    QTableView* telemetryTable_ = nullptr;
    QSlider* replaySlider_ = nullptr;
    QPushButton* replayPlayPauseBtn_ = nullptr;
    QPushButton* replayPrevBtn_ = nullptr;
    QPushButton* replayNextBtn_ = nullptr;
    QPushButton* replayLiveBtn_ = nullptr;
    QComboBox* replaySpeedCombo_ = nullptr;
    QLabel* replayTimeLabel_ = nullptr;

#ifdef AEROGRID_HAS_TELEMETRY_QT
    TelemetryTableModel* telemetryModel_ = nullptr;
    ChartDashboard* chartDashboard_ = nullptr;
#else
    QStandardItemModel* mockTelemetryModel_ = nullptr;
#endif
};

#endif