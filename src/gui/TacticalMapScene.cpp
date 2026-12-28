#include "gui/TacticalMapScene.h"

#include <QGraphicsSceneMouseEvent>
#include <QKeyEvent>
#include <QLineF>
#include <QPainter>
#include <QSet>
#include <algorithm>

TacticalMapScene::TacticalMapScene(QObject* parent) : QGraphicsScene(parent) {
    setSceneRect(0, 0, 800, 600);
}

bool TacticalMapScene::isPointStrictlyInsideMap(const QPointF& pt) const {
    const QRectF sr = sceneRect();
    return pt.x() >= sr.left() && pt.x() < sr.right() &&
           pt.y() >= sr.top() && pt.y() < sr.bottom();
}

void TacticalMapScene::cancelDrawingPreview() {
    drawingObstacle_ = false;
    if (previewRectItem_) {
        removeItem(previewRectItem_);
        delete previewRectItem_;
        previewRectItem_ = nullptr;
    }
    if (previewCircleItem_) {
        removeItem(previewCircleItem_);
        delete previewCircleItem_;
        previewCircleItem_ = nullptr;
    }
}

void TacticalMapScene::setInteractionMode(InteractionMode mode) {
    if (mode_ != mode) {
        cancelDrawingPreview();
    }
    mode_ = mode;
}

void TacticalMapScene::setSelectedUavId(int uavId) {
    selectedUavId_ = uavId;
    for (auto it = uavItems_.begin(); it != uavItems_.end(); ++it) {
        it.value()->setSelected(it.key() == uavId);
    }
    updatePathVisibility();
}

void TacticalMapScene::updatePathVisibility() {
    for (auto it = pathItems_.begin(); it != pathItems_.end(); ++it) {
        const bool vis = showPaths_ && (!showSelectedPathOnly_ || it.key() == selectedUavId_);
        it.value()->setVisible(vis);
    }
}

void TacticalMapScene::setShowBaseRange(bool visible) {
    showBaseRange_ = visible;
    if (baseRangeItem_) baseRangeItem_->setVisible(hasBase_ && showBaseRange_);
}

void TacticalMapScene::setShowRelayRanges(bool visible) {
    showRelayRanges_ = visible;
    for (auto* item : relayRangeItems_) item->setVisible(showRelayRanges_);
}

void TacticalMapScene::setShowPaths(bool visible) {
    showPaths_ = visible;
    updatePathVisibility();
}

void TacticalMapScene::setShowSelectedPathOnly(bool onlySelected) {
    showSelectedPathOnly_ = onlySelected;
    updatePathVisibility();
}

void TacticalMapScene::setShowThreatZones(bool visible) {
    showThreatZones_ = visible;
    for (auto* item : zoneItems_) item->setVisible(showThreatZones_);
}

void TacticalMapScene::setShowGrid(bool visible) {
    showGrid_ = visible;
    invalidate(sceneRect(), QGraphicsScene::BackgroundLayer);
}

void TacticalMapScene::updateBaseGraphics(const GuiWorldSnapshot& snapshot) {
    hasBase_ = snapshot.baseCommRange > 0.0;

    if (!baseRangeItem_) {
        baseRangeItem_ = addEllipse(QRectF(),
            QPen(QColor(56, 189, 248, 140), 1.5, Qt::DashLine),
            QBrush(QColor(56, 189, 248, 18)));
        baseRangeItem_->setZValue(5.0);
        baseRangeItem_->setAcceptedMouseButtons(Qt::NoButton);
    }

    if (!baseMarkerItem_) {
        baseMarkerItem_ = addRect(QRectF(),
            QPen(QColor(186, 230, 253), 2.0),
            QBrush(QColor(14, 165, 233)));
        baseMarkerItem_->setZValue(35.0);
        baseMarkerItem_->setAcceptedMouseButtons(Qt::NoButton);
    }

    if (!baseLabelItem_) {
        baseLabelItem_ = addSimpleText("BASE");
        baseLabelItem_->setBrush(QBrush(QColor(125, 211, 252)));
        baseLabelItem_->setFont(QFont("Segoe UI", 9, QFont::Bold));
        baseLabelItem_->setZValue(35.0);
        baseLabelItem_->setAcceptedMouseButtons(Qt::NoButton);
    }

    baseRangeItem_->setVisible(hasBase_ && showBaseRange_);
    baseMarkerItem_->setVisible(hasBase_);
    baseLabelItem_->setVisible(hasBase_);
    if (!hasBase_) return;

    const QPointF c = snapshot.basePosition;
    const double r = snapshot.baseCommRange;
    baseRangeItem_->setRect(c.x() - r, c.y() - r, 2.0 * r, 2.0 * r);
    baseMarkerItem_->setRect(c.x() - 7.0, c.y() - 7.0, 14.0, 14.0);
    baseLabelItem_->setPos(c.x() + 10.0, c.y() - 10.0);
}

void TacticalMapScene::renderWorld(const GuiWorldSnapshot& s) {
    if (sceneRect().width() != s.width || sceneRect().height() != s.height) {
        setSceneRect(0, 0, s.width, s.height);
    }
    updateBaseGraphics(s);

    // 1. Obstacles (Z=10)
    QSet<QString> activeObs;
    for (const auto& obs : s.obstacles) {
        const QString key = obs.sourceId.isEmpty()
            ? QStringLiteral("obs#%1").arg(obs.id)
            : obs.sourceId;
        activeObs.insert(key);

        if (obstacleItems_.contains(key) && obstacleItems_[key].shape != obs.shape) {
            removeItem(obstacleItems_[key].item);
            delete obstacleItems_[key].item;
            obstacleItems_.remove(key);
        }

        const QRectF circleBounds(
            obs.center.x() - obs.radius,
            obs.center.y() - obs.radius,
            2.0 * obs.radius,
            2.0 * obs.radius
        );

        if (!obstacleItems_.contains(key)) {
            QAbstractGraphicsShapeItem* item = nullptr;
            if (obs.shape == ZoneShapeType::Circle) {
                item = addEllipse(circleBounds, QPen(Qt::gray), QBrush(QColor(71, 85, 105)));
            } else {
                item = addRect(obs.rect, QPen(Qt::gray), QBrush(QColor(71, 85, 105)));
            }
            item->setZValue(10);
            item->setAcceptedMouseButtons(Qt::NoButton);
            obstacleItems_.insert(key, {obs.shape, item});
        } else {
            if (obs.shape == ZoneShapeType::Circle) {
                static_cast<QGraphicsEllipseItem*>(obstacleItems_[key].item)->setRect(circleBounds);
            } else {
                static_cast<QGraphicsRectItem*>(obstacleItems_[key].item)->setRect(obs.rect);
            }
        }
    }
    for (auto it = obstacleItems_.begin(); it != obstacleItems_.end();) {
        if (!activeObs.contains(it.key())) {
            removeItem(it.value().item);
            delete it.value().item;
            it = obstacleItems_.erase(it);
        } else ++it;
    }

    // 2. Zones (Z=20 / 30)
    QSet<QString> activeZones;
    for (const auto& z : s.zones) {
        const QString key = z.sourceId.isEmpty()
            ? QStringLiteral("zone#%1").arg(z.id)
            : z.sourceId;
        activeZones.insert(key);
        if (!zoneItems_.contains(key)) {
            auto* item = new ThreatZoneItem(z);
            addItem(item);
            item->setVisible(showThreatZones_);
            zoneItems_.insert(key, item);
        } else {
            zoneItems_[key]->setZone(z);
            zoneItems_[key]->setVisible(showThreatZones_);
        }
    }
    for (auto it = zoneItems_.begin(); it != zoneItems_.end();) {
        if (!activeZones.contains(it.key())) {
            removeItem(it.value());
            delete it.value();
            it = zoneItems_.erase(it);
        } else ++it;
    }

    // 3. UAVs, Paths & Relay Ranges (Z=6 / 40 / 50)
    QSet<int> activeUavs;
    QSet<int> activeRelayRanges;
    for (const auto& u : s.uavs) {
        activeUavs.insert(u.id);
        if (!uavItems_.contains(u.id)) {
            auto* item = new UAVGraphicsItem(u.id);
            addItem(item);
            uavItems_.insert(u.id, item);
        }
        uavItems_[u.id]->updateFromSnapshot(u);

        if (!pathItems_.contains(u.id)) {
            auto* pItem = new PathGraphicsItem();
            addItem(pItem);
            pathItems_.insert(u.id, pItem);
        }
        pathItems_[u.id]->setWaypoints(u.plannedPath);

        if (u.type == GuiUAVType::Relay && u.commRange > 0.0) {
            activeRelayRanges.insert(u.id);
            if (!relayRangeItems_.contains(u.id)) {
                auto* rItem = addEllipse(QRectF(),
                    QPen(QColor(168, 85, 247, 150), 1.5, Qt::DashLine),
                    QBrush(QColor(168, 85, 247, 22)));
                rItem->setZValue(6.0);
                rItem->setAcceptedMouseButtons(Qt::NoButton);
                rItem->setVisible(showRelayRanges_);
                relayRangeItems_.insert(u.id, rItem);
            }
            const double r = u.commRange;
            relayRangeItems_[u.id]->setRect(
                u.position.x() - r, u.position.y() - r, 2.0 * r, 2.0 * r);
        }
    }
    for (auto it = uavItems_.begin(); it != uavItems_.end();) {
        if (!activeUavs.contains(it.key())) {
            removeItem(it.value());
            delete it.value();
            it = uavItems_.erase(it);
        } else ++it;
    }
    for (auto it = pathItems_.begin(); it != pathItems_.end();) {
        if (!activeUavs.contains(it.key())) {
            removeItem(it.value());
            delete it.value();
            it = pathItems_.erase(it);
        } else ++it;
    }
    for (auto it = relayRangeItems_.begin(); it != relayRangeItems_.end();) {
        if (!activeRelayRanges.contains(it.key())) {
            removeItem(it.value());
            delete it.value();
            it = relayRangeItems_.erase(it);
        } else ++it;
    }
    updatePathVisibility();
}

void TacticalMapScene::drawBackground(QPainter* painter, const QRectF& rect) {
    painter->fillRect(rect, QColor(15, 23, 42));
    QRectF sr = sceneRect();

    if (showGrid_) {
        painter->setPen(QPen(QColor(30, 41, 59), 1));
        const int gridStep = 50;
        for (int x = 0; x <= sr.width(); x += gridStep)
            painter->drawLine(x, 0, x, sr.height());
        for (int y = 0; y <= sr.height(); y += gridStep)
            painter->drawLine(0, y, sr.width(), y);
    }

    painter->setPen(QPen(QColor(56, 189, 248, 120), 2));
    painter->drawRect(sr);
}

void TacticalMapScene::mousePressEvent(QGraphicsSceneMouseEvent* event) {
    if (event->button() == Qt::RightButton && drawingObstacle_) {
        cancelDrawingPreview();
        emit statusMessage(QStringLiteral("Engel çizimi iptal edildi."));
        event->accept();
        return;
    }

    const QPointF pt = event->scenePos();

    if (mode_ == InteractionMode::Select) {
        QGraphicsScene::mousePressEvent(event);
        for (auto* item : selectedItems()) {
            if (auto* uav = dynamic_cast<UAVGraphicsItem*>(item)) {
                selectedUavId_ = uav->uavId();
                emit uavSelected(selectedUavId_);
                updatePathVisibility();
                return;
            }
        }
        return;
    }

    if (mode_ == InteractionMode::Pan) {
        QGraphicsScene::mousePressEvent(event);
        return;
    }

    if (!isPointStrictlyInsideMap(pt)) {
        emit statusMessage(QStringLiteral("Seçilen nokta harita sınırları dışında (0 <= x < W, 0 <= y < H)."));
        return;
    }

    if (mode_ == InteractionMode::SetWaypoint) {
        if (selectedUavId_ < 0) {
            emit statusMessage(QStringLiteral("Hedef atamak için önce bir İHA seçin."));
            return;
        }
        emit waypointRequested(selectedUavId_, pt);
    } else if (mode_ == InteractionMode::AddRadar) {
        emit addRadarRequested(pt, defaultZoneRadius_);
    } else if (mode_ == InteractionMode::AddNoFly) {
        emit addNoFlyRequested(pt, defaultZoneRadius_);
    } else if (mode_ == InteractionMode::AddObstacleCircle && event->button() == Qt::LeftButton) {
        cancelDrawingPreview();
        drawingObstacle_ = true;
        drawStartPos_ = pt;
        const double r = defaultZoneRadius_;
        previewCircleItem_ = addEllipse(
            QRectF(pt.x() - r, pt.y() - r, 2.0 * r, 2.0 * r),
            QPen(QColor(226, 232, 240), 1.5, Qt::DashLine),
            QBrush(QColor(100, 116, 139, 90)));
        previewCircleItem_->setZValue(60.0);
        previewCircleItem_->setAcceptedMouseButtons(Qt::NoButton);
        event->accept();
    } else if (mode_ == InteractionMode::AddObstacleRect && event->button() == Qt::LeftButton) {
        cancelDrawingPreview();
        drawingObstacle_ = true;
        drawStartPos_ = pt;
        previewRectItem_ = addRect(
            QRectF(pt, pt),
            QPen(QColor(226, 232, 240), 1.5, Qt::DashLine),
            QBrush(QColor(100, 116, 139, 90)));
        previewRectItem_->setZValue(60.0);
        previewRectItem_->setAcceptedMouseButtons(Qt::NoButton);
        event->accept();
    }
}

void TacticalMapScene::mouseMoveEvent(QGraphicsSceneMouseEvent* event) {
    if (drawingObstacle_) {
        const QPointF cur = event->scenePos();
        if (mode_ == InteractionMode::AddObstacleCircle && previewCircleItem_) {
            const double dist = QLineF(drawStartPos_, cur).length();
            const double r = (dist >= 5.0) ? dist : defaultZoneRadius_;
            previewCircleItem_->setRect(drawStartPos_.x() - r, drawStartPos_.y() - r, 2.0 * r, 2.0 * r);
            event->accept();
            return;
        }
        if (mode_ == InteractionMode::AddObstacleRect && previewRectItem_) {
            const QRectF sr = sceneRect();
            const QPointF clamped(
                std::clamp(cur.x(), sr.left(), sr.right()),
                std::clamp(cur.y(), sr.top(), sr.bottom()));
            previewRectItem_->setRect(QRectF(drawStartPos_, clamped).normalized());
            event->accept();
            return;
        }
    }
    QGraphicsScene::mouseMoveEvent(event);
}

void TacticalMapScene::mouseReleaseEvent(QGraphicsSceneMouseEvent* event) {
    if (drawingObstacle_ && event->button() == Qt::LeftButton) {
        const QPointF cur = event->scenePos();
        const InteractionMode activeMode = mode_;
        const QPointF startPos = drawStartPos_;
        cancelDrawingPreview();

        if (activeMode == InteractionMode::AddObstacleCircle) {
            const double dist = QLineF(startPos, cur).length();
            const double radius = (dist >= 5.0) ? dist : defaultZoneRadius_;
            if (radius < 5.0) {
                emit statusMessage(QStringLiteral("Engel yarıçapı en az 5 m olmalıdır."));
                event->accept();
                return;
            }
            ObstacleSnapshot obs;
            obs.shape = ZoneShapeType::Circle;
            obs.center = startPos;
            obs.radius = radius;
            obs.rect = QRectF(startPos.x() - radius, startPos.y() - radius, 2.0 * radius, 2.0 * radius);
            emit addObstacleRequested(obs);
            event->accept();
            return;
        }

        if (activeMode == InteractionMode::AddObstacleRect) {
            const QRectF sr = sceneRect();
            const QPointF clamped(
                std::clamp(cur.x(), sr.left(), sr.right()),
                std::clamp(cur.y(), sr.top(), sr.bottom()));
            const QRectF rect = QRectF(startPos, clamped).normalized();
            if (rect.width() < 5.0 || rect.height() < 5.0) {
                emit statusMessage(QStringLiteral("Dikdörtgen engel çok küçük (en az 5x5 m)."));
                event->accept();
                return;
            }
            ObstacleSnapshot obs;
            obs.shape = ZoneShapeType::Rectangle;
            obs.rect = rect;
            obs.center = rect.center();
            obs.radius = 0.0;
            emit addObstacleRequested(obs);
            event->accept();
            return;
        }
    }
    QGraphicsScene::mouseReleaseEvent(event);
}

void TacticalMapScene::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Escape && drawingObstacle_) {
        cancelDrawingPreview();
        emit statusMessage(QStringLiteral("Engel çizimi iptal edildi."));
        event->accept();
        return;
    }
    QGraphicsScene::keyPressEvent(event);
}