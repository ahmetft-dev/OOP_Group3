
#ifndef AEROGRID_PATH_GRAPHICS_ITEM_H
#define AEROGRID_PATH_GRAPHICS_ITEM_H

#include <QGraphicsPathItem>
#include <QVector>
#include <QPointF>

class PathGraphicsItem : public QGraphicsPathItem {
public:
    explicit PathGraphicsItem(QGraphicsItem* parent = nullptr);
    void setWaypoints(const QVector<QPointF>& waypoints);
};

#endif