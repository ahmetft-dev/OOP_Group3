// TacticalMapView.cpp
#include "..\..\include\gui\TacticalMapView.h"
#include <QWheelEvent>
#include <QMouseEvent>

TacticalMapView::TacticalMapView(QGraphicsScene* scene, QWidget* parent)
    : QGraphicsView(scene, parent) {
    setRenderHint(QPainter::Antialiasing);
    setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    setViewportUpdateMode(QGraphicsView::MinimalViewportUpdate);
    setMouseTracking(true);
}

void TacticalMapView::setInteractionMode(InteractionMode mode) {
    if (mode == InteractionMode::Pan) {
        setDragMode(QGraphicsView::ScrollHandDrag);
    } else {
        setDragMode(QGraphicsView::NoDrag);
    }
}

void TacticalMapView::mouseMoveEvent(QMouseEvent* event) {
    emit mouseWorldPositionChanged(mapToScene(event->pos()));
    QGraphicsView::mouseMoveEvent(event);
}

void TacticalMapView::wheelEvent(QWheelEvent* event) {
    constexpr double step = 1.15;
    const double factor = (event->angleDelta().y() > 0) ? step : (1.0 / step);
    const double targetZoom = zoomFactor_ * factor;
    if (targetZoom < kMinZoom || targetZoom > kMaxZoom) {
        event->accept();
        return;
    }
    zoomFactor_ = targetZoom;
    scale(factor, factor);
    event->accept();
}