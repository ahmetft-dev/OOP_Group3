<<<<<<< HEAD
#include "gui/ThreatZoneItem.h"
=======
// ThreatZoneItem.cpp
#include "..\..\include\gui\ThreatZoneItem.h"
>>>>>>> origin/main
#include <QPainter>

ThreatZoneItem::ThreatZoneItem(const ZoneSnapshot& zone, QGraphicsItem* parent)
    : QGraphicsItem(parent) {
    setZoneGeometry(zone.center, zone.radius, zone.type);
}

void ThreatZoneItem::setZoneGeometry(const QPointF& center, double radius, ZoneType type) {
    prepareGeometryChange();
    type_ = type;
    radius_ = radius;
    setPos(center);
    setZValue(type_ == ZoneType::NoFly ? 20 : 30);
    update();
}

QRectF ThreatZoneItem::boundingRect() const {
    return QRectF(-radius_ - 2, -radius_ - 2, (radius_ + 2) * 2, (radius_ + 2) * 2);
}

void ThreatZoneItem::paint(QPainter* painter, const QStyleOptionGraphicsItem*, QWidget*) {
    painter->setRenderHint(QPainter::Antialiasing);
    if (type_ == ZoneType::Radar) {
        painter->setPen(QPen(QColor(239, 68, 68, 220), 2, Qt::DashLine));
        painter->setBrush(QColor(239, 68, 68, 45));
        painter->drawEllipse(QPointF(0, 0), radius_, radius_);
        painter->drawText(QRectF(-25, -8, 50, 16), Qt::AlignCenter, "RADAR");
    } else {
        painter->setPen(QPen(QColor(245, 158, 11, 220), 2));
        QBrush hatch(QColor(245, 158, 11, 60), Qt::BDiagPattern);
        painter->setBrush(hatch);
        painter->drawEllipse(QPointF(0, 0), radius_, radius_);
        painter->drawText(QRectF(-30, -8, 60, 16), Qt::AlignCenter, "NO-FLY");
    }
}