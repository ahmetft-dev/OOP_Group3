// UAVGraphicsItem.cpp
#include "gui/UAVGraphicsItem.h"
#include <QPainter>
#include <QtMath>

UAVGraphicsItem::UAVGraphicsItem(int id, QGraphicsItem* parent)
    : QGraphicsItem(parent) {
    snapshot_.id = id;
    setZValue(50);
    setFlags(QGraphicsItem::ItemIsSelectable);
    setAcceptHoverEvents(true);
}

void UAVGraphicsItem::updateFromSnapshot(const GuiUAVSnapshot& s) {
    if (snapshot_.landedAtBase != s.landedAtBase) {
        prepareGeometryChange();
    }
    snapshot_ = s;
    setPos(s.position);
    setRotation(qRadiansToDegrees(s.headingRad));

    auto modeStr = [](GuiFlightMode m) {
        switch (m) {
            case GuiFlightMode::Idle:           return "Idle";
            case GuiFlightMode::FollowingRoute: return "Following Route";
            case GuiFlightMode::Evading:        return "Evading";
            case GuiFlightMode::ReturningHome:  return "Returning Home";
            case GuiFlightMode::Completed:      return "Completed";
            case GuiFlightMode::Emergency:      return "Emergency";
        }
        return "Unknown";
    };
    auto commStr = [](GuiCommStatus c) {
        switch (c) {
            case GuiCommStatus::Connected:    return "Connected";
            case GuiCommStatus::Relayed:      return "Relayed";
            case GuiCommStatus::Disconnected: return "Disconnected";
        }
        return "";
    };

    const QString altText = s.landedAtBase
        ? QStringLiteral("İrtifa: 0 m (Landed at base)")
        : (s.altitudeIsEstimated
               ? QString("Görsel İrtifa: %1 m").arg(s.altitude, 0, 'f', 0)
               : QString("İrtifa: %1 m").arg(s.altitude, 0, 'f', 0));

    const QString modeText = s.landedAtBase
        ? QStringLiteral("Landed at base")
        : QString::fromUtf8(modeStr(s.mode));

    setToolTip(QString("UAV #%1\nSpeed: %2 m/s\n%3\nBattery: %4%\nMode: %5\nComm: %6")
                   .arg(s.id)
                   .arg(s.speed, 0, 'f', 1)
                   .arg(altText)
                   .arg(s.battery, 0, 'f', 1)
                   .arg(modeText)
                   .arg(QString::fromUtf8(commStr(s.comm))));
    update();
}

QRectF UAVGraphicsItem::boundingRect() const {
    if (snapshot_.landedAtBase) {
        return QRectF(-68, -68, 136, 136);
    }
    return QRectF(-22, -22, 44, 44);
}

void UAVGraphicsItem::paint(QPainter* painter, const QStyleOptionGraphicsItem*, QWidget*) {
    painter->setRenderHint(QPainter::Antialiasing);

    // Seçim halkası
    if (isSelected()) {
        painter->setPen(QPen(QColor(0, 255, 180), 2, Qt::DashLine));
        painter->setBrush(Qt::NoBrush);
        painter->drawEllipse(QRectF(-18, -18, 36, 36));
    }

    // Tip rengi
    QColor bodyColor = QColor(56, 189, 248); // Recon (Mavi)
    if (snapshot_.type == GuiUAVType::Cargo) bodyColor = QColor(250, 204, 21); // Sarı
    else if (snapshot_.type == GuiUAVType::Relay) bodyColor = QColor(168, 85, 247); // Mor

    if (snapshot_.landedAtBase) bodyColor = QColor(148, 163, 184); // Üsse inmiş
    else if (snapshot_.mode == GuiFlightMode::Emergency) bodyColor = QColor(239, 68, 68);

    painter->setPen(QPen(Qt::white, 1.5));
    painter->setBrush(bodyColor);

    // Tip şekli (0 derece = +X yönü)
    if (snapshot_.type == GuiUAVType::Recon) {
        QPolygonF tri;
        tri << QPointF(14, 0) << QPointF(-10, -9) << QPointF(-6, 0) << QPointF(-10, 9);
        painter->drawPolygon(tri);
    } else if (snapshot_.type == GuiUAVType::Cargo) {
        painter->drawRect(QRectF(-10, -8, 20, 16));
        painter->drawLine(10, 0, 14, 0);
    } else {
        QPolygonF diamond;
        diamond << QPointF(12, 0) << QPointF(0, -10) << QPointF(-12, 0) << QPointF(0, 10);
        painter->drawPolygon(diamond);
    }

    // Düşük batarya uyarısı
    if (snapshot_.battery < 20.0) {
        painter->setPen(QPen(Qt::red, 2));
        painter->drawEllipse(QPointF(-12, -12), 4, 4);
    }

    // İletişim kopuk uyarısı
    if (snapshot_.comm == GuiCommStatus::Disconnected) {
        painter->setPen(QPen(QColor(255, 140, 0), 2));
        painter->drawLine(8, -14, 15, -7);
        painter->drawLine(15, -14, 8, -7);
    }

    // ID ve iniş etiketi (dönüşten etkilenmemesi için ters döndürülür)
    painter->save();
    painter->rotate(-rotation());
    painter->setPen(Qt::white);
    painter->setFont(QFont("Consolas", 8, QFont::Bold));
    painter->drawText(QRectF(-15, 12, 30, 12), Qt::AlignCenter, QString("U%1").arg(snapshot_.id));
    if (snapshot_.landedAtBase) {
        painter->setPen(QColor(134, 239, 172));
        painter->setFont(QFont("Consolas", 7, QFont::Bold));
        painter->drawText(QRectF(-56, 24, 112, 12), Qt::AlignCenter, QStringLiteral("Landed at base"));
    }
    painter->restore();
}