#ifndef AEROGRID_MAINWINDOW_H
#define AEROGRID_MAINWINDOW_H

#include <QMainWindow>
#include <QTimer>
#include <QTableView>
#include <QStandardItemModel>
#include <QSlider>
#include "SimulationTypes.h"
#include "TacticalMapScene.h"
#include "TacticalMapView.h"
#include "RadarSweepWidget.h"
#include "ControlPanelDock.h"

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    void bindEngine(ISimulationEngine* engine);
    void refreshSnapshot();

private slots:
    void onSimulationTick();
    void onLoadJson();

private:
    void applyDarkTheme();
    void setupUi();
    void updateTelemetryPlaceholder(const WorldSnapshot& s);

    ISimulationEngine* engine_ = nullptr;
    QTimer simTimer_;
    int selectedUavId_ = -1;

    TacticalMapScene* mapScene_ = nullptr;
    TacticalMapView* mapView_ = nullptr;
    RadarSweepWidget* radarWidget_ = nullptr;
    ControlPanelDock* controlPanel_ = nullptr;
    QTableView* telemetryTable_ = nullptr;
    QStandardItemModel* mockTelemetryModel_ = nullptr;
};

#endif