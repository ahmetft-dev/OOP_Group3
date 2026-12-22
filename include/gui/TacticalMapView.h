#ifndef AEROGRID_TACTICAL_MAP_VIEW_H
#define AEROGRID_TACTICAL_MAP_VIEW_H

#include <QGraphicsView>
#include "SimulationTypes.h"

class TacticalMapView : public QGraphicsView {
    Q_OBJECT
    double zoomFactor_ = 1.0;
    static constexpr double kMinZoom = 0.35;
    static constexpr double kMaxZoom = 4.0;
public:
    explicit TacticalMapView(QGraphicsScene* scene, QWidget* parent = nullptr);
    void setInteractionMode(InteractionMode mode);

signals:
    void mouseWorldPositionChanged(const QPointF& worldPos);

protected:
    void wheelEvent(QWheelEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
};

#endif