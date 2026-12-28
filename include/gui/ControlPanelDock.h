#ifndef AEROGRID_CONTROL_PANEL_DOCK_H
#define AEROGRID_CONTROL_PANEL_DOCK_H

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QWidget>
#include "gui/SimulationTypes.h"

class ControlPanelDock : public QWidget {
    Q_OBJECT
public:
    explicit ControlPanelDock(QWidget* parent = nullptr);
    void updateSelectedUav(const GuiUAVSnapshot* uav, const GuiWorldSnapshot* world = nullptr);
    void setFormationSelection(const QString& formation);
<<<<<<< HEAD
    void updateFormationStatus(const GuiFormationStatus& status, bool hasStatus);
    void updateRelaySummary(const GuiWorldSnapshot& world);
=======
>>>>>>> origin/main
    void setActiveMode(InteractionMode mode);

signals:
    void modeChanged(InteractionMode mode);
    void formationChanged(const QString& formation);
    void zoneRadiusChanged(double radius);
    void addUavRequested();

    void baseRangeToggled(bool visible);
    void relayRangesToggled(bool visible);
    void pathsToggled(bool visible);
    void selectedPathOnlyToggled(bool onlySelected);
    void threatZonesToggled(bool visible);
    void gridToggled(bool visible);

private:
<<<<<<< HEAD
    QLabel* formationStatusLabel_ = nullptr;
    QLabel* relaySummaryLabel_ = nullptr;
=======
>>>>>>> origin/main
    QLabel* uavInfoLabel_ = nullptr;
    QComboBox* formationCombo_ = nullptr;
    QDoubleSpinBox* radiusSpin_ = nullptr;
    QLabel* activeModeLabel_ = nullptr;
};

#endif