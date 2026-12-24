#ifndef AEROGRID_CONTROL_PANEL_DOCK_H
#define AEROGRID_CONTROL_PANEL_DOCK_H
#include <QWidget>
#include <QLabel>
#include <QComboBox>
#include <QDoubleSpinBox>
#include "SimulationTypes.h"

class ControlPanelDock : public QWidget {
    Q_OBJECT
public:
    explicit ControlPanelDock(QWidget* parent = nullptr);
    void updateSelectedUav(const GuiUAVSnapshot* uav);
    void setFormationSelection(const QString& formation);
    void updateFormationStatus(const GuiFormationStatus& status, bool hasStatus);
    void setActiveMode(InteractionMode mode);

signals:
    void modeChanged(InteractionMode mode);
    void formationChanged(const QString& formation);
    void zoneRadiusChanged(double radius);

    void baseRangeToggled(bool visible);
    void relayRangesToggled(bool visible);
    void pathsToggled(bool visible);
    void selectedPathOnlyToggled(bool onlySelected);
    void threatZonesToggled(bool visible);
    void gridToggled(bool visible);

private:
    QLabel* formationStatusLabel_ = nullptr;
    QLabel* uavInfoLabel_ = nullptr;
    QComboBox* formationCombo_ = nullptr;
    QDoubleSpinBox* radiusSpin_ = nullptr;
    QLabel* activeModeLabel_ = nullptr;
};

#endif