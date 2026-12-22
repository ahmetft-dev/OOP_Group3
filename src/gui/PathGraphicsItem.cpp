#include "..\..\include\gui\PathGraphicsItem.h"
#include <QPainterPath>
#include <QPen>

PathGraphicsItem::PathGraphicsItem(QGraphicsItem* parent)
    : QGraphicsPathItem(parent) {
    setZValue(40);
    QPen pen(QColor(56, 189, 248, 180), 1.8, Qt::DashLine);
    setPen(pen);
}

void PathGraphicsItem::setWaypoints(const QVector<QPointF>& waypoints) {
    QPainterPath path;
    if (!waypoints.isEmpty()) {
        path.moveTo(waypoints.first());
        for (int i = 1; i < waypoints.size(); ++i) {
            path.lineTo(waypoints[i]);
        }
    }
    setPath(path);
}