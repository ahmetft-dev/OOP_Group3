#ifndef AEROGRID_THREAT_ZONE_ITEM_H
#define AEROGRID_THREAT_ZONE_ITEM_H

#include <QGraphicsItem>
#include <QPainterPath>
#include "SimulationTypes.h"

class ThreatZoneItem : public QGraphicsItem {
public:
    explicit ThreatZoneItem(const ZoneSnapshot& zone, QGraphicsItem* parent = nullptr);

    void setZone(const ZoneSnapshot& zone);
    void setZoneGeometry(const QPointF& center, double radius, ZoneType type);

    ZoneType zoneType() const { return type_; }
    ZoneShapeType zoneShape() const { return shape_; }
    QString sourceId() const { return sourceId_; }
    QRectF geometryRect() const { return localRect_; }

    QRectF boundingRect() const override;
    QPainterPath shape() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

private:
    QRectF labelRect() const;

    ZoneType type_ = ZoneType::Radar;
    ZoneShapeType shape_ = ZoneShapeType::Circle;
    double radius_ = 50.0;
    QRectF localRect_;
    double cost_ = 0.0;
    QString sourceId_;
};

#endif