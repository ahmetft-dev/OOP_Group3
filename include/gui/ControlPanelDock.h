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

signals:
    void modeChanged(InteractionMode mode);
    void formationChanged(const QString& formation);
    void zoneRadiusChanged(double radius);

private:
    QLabel* uavInfoLabel_ = nullptr;
    QComboBox* formationCombo_ = nullptr;
    QDoubleSpinBox* radiusSpin_ = nullptr;
};

#endif