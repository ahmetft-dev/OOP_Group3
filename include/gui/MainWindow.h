#ifndef AEROGRID_MAINWINDOW_H
#define AEROGRID_MAINWINDOW_H

#include <QMainWindow>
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

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    void bindEngine(ISimulationEngine* engine);
    void refreshSnapshot();

private slots:
    void onSimulationTick();
    void onLoadJson();
    void onReplaySliderChanged(int index);

private:
    void applyDarkTheme();
    void setupUi();
    void renderSnapshot(const GuiWorldSnapshot& s);
    void syncReplaySlider();
    void updateTelemetryFallback(const GuiWorldSnapshot& s);

    ISimulationEngine* engine_ = nullptr;
    QTimer simTimer_;
    int selectedUavId_ = -1;

    TacticalMapScene* mapScene_ = nullptr;
    TacticalMapView* mapView_ = nullptr;
    RadarSweepWidget* radarWidget_ = nullptr;
    ControlPanelDock* controlPanel_ = nullptr;
    QTableView* telemetryTable_ = nullptr;
    QSlider* replaySlider_ = nullptr;

#ifdef AEROGRID_HAS_TELEMETRY_QT
    TelemetryTableModel* telemetryModel_ = nullptr;
    ChartDashboard* chartDashboard_ = nullptr;
#else
    QStandardItemModel* mockTelemetryModel_ = nullptr;
#endif
};

#endif