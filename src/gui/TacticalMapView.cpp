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

void TacticalMapView::wheelEvent(QWheelEvent* event) {
    constexpr double scaleFactor = 1.15;
    if (event->angleDelta().y() > 0) scale(scaleFactor, scaleFactor);
    else scale(1.0 / scaleFactor, 1.0 / scaleFactor);
}

void TacticalMapView::mouseMoveEvent(QMouseEvent* event) {
    emit mouseWorldPositionChanged(mapToScene(event->pos()));
    QGraphicsView::mouseMoveEvent(event);
}