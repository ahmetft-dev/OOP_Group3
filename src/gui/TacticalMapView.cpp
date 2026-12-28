#include "gui/TacticalMapView.h"
#include <QMouseEvent>
#include <QResizeEvent>
#include <QShowEvent>
#include <QTimer>
#include <QWheelEvent>
#include <algorithm>

TacticalMapView::TacticalMapView(QGraphicsScene* scene, QWidget* parent)
    : QGraphicsView(scene, parent) {
    setRenderHint(QPainter::Antialiasing);
    setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    setViewportUpdateMode(QGraphicsView::MinimalViewportUpdate);
    setMouseTracking(true);
}

void TacticalMapView::setInteractionMode(InteractionMode mode) {
    mode_ = mode;
    if (mode == InteractionMode::Pan) {
        setDragMode(QGraphicsView::ScrollHandDrag);
    } else {
        setDragMode(QGraphicsView::NoDrag);
    }
}

void TacticalMapView::resetViewToScene() {
    if (!scene() || scene()->sceneRect().isEmpty()) {
        resetTransform();
        zoomFactor_ = 1.0;
        pendingFitToScene_ = false;
        return;
    }

    if (!isVisible() || viewport()->width() < 100 || viewport()->height() < 100) {
        resetTransform();
        zoomFactor_ = 1.0;
        pendingFitToScene_ = true;
        return;
    }

    pendingFitToScene_ = false;
    resetTransform();
    const QRectF fitRect = scene()->sceneRect().adjusted(-20.0, -20.0, 20.0, 20.0);
    fitInView(fitRect, Qt::KeepAspectRatio);
    const double sx = transform().m11();
    zoomFactor_ = (sx > 0.0) ? sx : 1.0;
}

void TacticalMapView::showEvent(QShowEvent* event) {
    QGraphicsView::showEvent(event);
    if (pendingFitToScene_) {
        QTimer::singleShot(0, this, [this]() {
            if (pendingFitToScene_) {
                resetViewToScene();
            }
        });
    }
}

void TacticalMapView::resizeEvent(QResizeEvent* event) {
    QGraphicsView::resizeEvent(event);
    if (pendingFitToScene_ && isVisible() && viewport()->width() >= 100 && viewport()->height() >= 100) {
        resetViewToScene();
    }
}

void TacticalMapView::mouseMoveEvent(QMouseEvent* event) {
    emit mouseWorldPositionChanged(mapToScene(event->pos()));
    QGraphicsView::mouseMoveEvent(event);
}

void TacticalMapView::wheelEvent(QWheelEvent* event) {
    constexpr double step = 1.15;
    const double factor = (event->angleDelta().y() > 0) ? step : (1.0 / step);
    const double targetZoom = std::clamp(zoomFactor_ * factor, kMinZoom, kMaxZoom);
    const double actualFactor = (zoomFactor_ > 0.0) ? (targetZoom / zoomFactor_) : 1.0;
    if (qFuzzyCompare(actualFactor, 1.0)) {
        event->accept();
        return;
    }
    zoomFactor_ = targetZoom;
    scale(actualFactor, actualFactor);
    event->accept();
}