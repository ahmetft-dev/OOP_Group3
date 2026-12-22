
#ifndef AEROGRID_RADAR_SWEEP_WIGIT_H
#define AEROGRID_RADAR_SWEEP_WIGIT_H

#include <QWidget>
#include <QTimer>
#include "SimulationTypes.h"

class RadarSweepWidget : public QWidget {
    Q_OBJECT
public:
    explicit RadarSweepWidget(QWidget* parent = nullptr);
    void updateFromSnapshot(const GuiWorldSnapshot& snapshot);
    void setActive(bool active);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    QTimer sweepTimer_;
    double sweepAngle_ = 0.0;
    GuiWorldSnapshot snapshot_;
};

#endif