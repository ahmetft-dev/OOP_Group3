#ifndef AEROGRID_THREAT_ZONE_ITEM_H
#define AEROGRID_THREAT_ZONE_ITEM_H

#include <QGraphicsItem>
#include "SimulationTypes.h"

class ThreatZoneItem : public QGraphicsItem {
public:
    explicit ThreatZoneItem(const ZoneSnapshot& zone, QGraphicsItem* parent = nullptr);

    void setZoneGeometry(const QPointF& center, double radius, ZoneType type);
    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

private:
    ZoneType type_ = ZoneType::Radar;
    double radius_ = 50.0;
};

#endif