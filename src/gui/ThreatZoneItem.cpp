#include "..\..\include\gui\ThreatZoneItem.h"
#include <QPainter>
#include <algorithm>

ThreatZoneItem::ThreatZoneItem(const ZoneSnapshot& zone, QGraphicsItem* parent)
    : QGraphicsItem(parent) {
    setZone(zone);
}

void ThreatZoneItem::setZone(const ZoneSnapshot& zone) {
    prepareGeometryChange();
    type_ = zone.type;
    shape_ = zone.shape;
    cost_ = zone.cost;
    sourceId_ = zone.sourceId;

    if (shape_ == ZoneShapeType::Rectangle) {
        const double w = std::max(0.0, zone.rect.width());
        const double h = std::max(0.0, zone.rect.height());
        radius_ = 0.0;
        localRect_ = QRectF(0.0, 0.0, w, h);
        setPos(zone.rect.topLeft());
    } else {
        radius_ = std::max(0.0, zone.radius);
        localRect_ = QRectF(-radius_, -radius_, 2.0 * radius_, 2.0 * radius_);
        setPos(zone.center);
    }

    setZValue(type_ == ZoneType::NoFly ? 20.0 : 30.0);
    update();
}

void ThreatZoneItem::setZoneGeometry(const QPointF& center, double radius, ZoneType type) {
    ZoneSnapshot z;
    z.type = type;
    z.shape = ZoneShapeType::Circle;
    z.center = center;
    z.radius = radius;
    z.sourceId = sourceId_;
    z.cost = cost_;
    setZone(z);
}

QRectF ThreatZoneItem::labelRect() const {
    const QPointF c = localRect_.center();
    return QRectF(c.x() - 42.0, c.y() - 9.0, 84.0, 18.0);
}

QPainterPath ThreatZoneItem::shape() const {
    QPainterPath path;
    if (shape_ == ZoneShapeType::Rectangle) {
        path.addRect(localRect_);
    } else {
        path.addEllipse(localRect_);
    }
    return path;
}

QRectF ThreatZoneItem::boundingRect() const {
    constexpr double penMargin = 2.0;
    return localRect_.adjusted(-penMargin, -penMargin, penMargin, penMargin)
        .united(labelRect().adjusted(-2.0, -2.0, 2.0, 2.0));
}

void ThreatZoneItem::paint(QPainter* painter, const QStyleOptionGraphicsItem*, QWidget*) {
    painter->setRenderHint(QPainter::Antialiasing);
    if (type_ == ZoneType::Radar) {
        painter->setPen(QPen(QColor(239, 68, 68, 220), 2, Qt::DashLine));
        painter->setBrush(QColor(239, 68, 68, 45));
        if (shape_ == ZoneShapeType::Rectangle) {
            painter->drawRect(localRect_);
        } else {
            painter->drawEllipse(localRect_);
        }
        const QString text = (cost_ > 0.0)
            ? QString("RADAR (%1)").arg(cost_, 0, 'f', 1)
            : QStringLiteral("RADAR");
        painter->drawText(labelRect(), Qt::AlignCenter, text);
    } else {
        painter->setPen(QPen(QColor(245, 158, 11, 220), 2));
        QBrush hatch(QColor(245, 158, 11, 60), Qt::BDiagPattern);
        painter->setBrush(hatch);
        if (shape_ == ZoneShapeType::Rectangle) {
            painter->drawRect(localRect_);
        } else {
            painter->drawEllipse(localRect_);
        }
        painter->drawText(labelRect(), Qt::AlignCenter, QStringLiteral("NO-FLY"));
    }
}