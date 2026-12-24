#ifndef AEROGRID_TACTICAL_MAP_H
#define AEROGRID_TACTICAL_MAP_H

#include <QGraphicsScene>
#include <QHash>
#include <QGraphicsRectItem>
#include <QGraphicsEllipseItem>
#include <QGraphicsSimpleTextItem>
#include "SimulationTypes.h"
#include "UAVGraphicsItem.h"
#include "ThreatZoneItem.h"
#include "PathGraphicsItem.h"

class TacticalMapScene : public QGraphicsScene {
    Q_OBJECT
public:
    explicit TacticalMapScene(QObject* parent = nullptr);

    void renderWorld(const GuiWorldSnapshot& snapshot);
    void setInteractionMode(InteractionMode mode);
    void setSelectedUavId(int uavId);
    void setDefaultZoneRadius(double radius) { defaultZoneRadius_ = radius; }
    
    void setShowBaseRange(bool visible);
    void setShowRelayRanges(bool visible);
    void setShowPaths(bool visible);
    void setShowSelectedPathOnly(bool onlySelected);
    void setShowThreatZones(bool visible);
    void setShowGrid(bool visible);

signals:
    void uavSelected(int uavId);
    void waypointRequested(int uavId, const QPointF& worldPos);
    void addRadarRequested(const QPointF& center, double radius);
    void addNoFlyRequested(const QPointF& center, double radius);
    void statusMessage(const QString& msg);

protected:
    void drawBackground(QPainter* painter, const QRectF& rect) override;
    void mousePressEvent(QGraphicsSceneMouseEvent* event) override;

private:
    InteractionMode mode_ = InteractionMode::Select;
    int selectedUavId_ = -1;
    double defaultZoneRadius_ = 75.0;

    struct ObstacleVisual {
        ZoneShapeType shape = ZoneShapeType::Rectangle;
        QAbstractGraphicsShapeItem* item = nullptr;
    };

    QHash<int, UAVGraphicsItem*> uavItems_;
    QHash<int, PathGraphicsItem*> pathItems_;
    QHash<QString, ThreatZoneItem*> zoneItems_;
    QHash<QString, ObstacleVisual> obstacleItems_;
    QHash<int, QGraphicsEllipseItem*> relayRangeItems_;
    
    void updateBaseGraphics(const GuiWorldSnapshot& snapshot);

    QGraphicsEllipseItem* baseRangeItem_ = nullptr;
    QGraphicsRectItem* baseMarkerItem_ = nullptr;
    QGraphicsSimpleTextItem* baseLabelItem_ = nullptr;

    void updatePathVisibility();

    bool hasBase_ = false;
    bool showBaseRange_ = true;
    bool showRelayRanges_ = true;
    bool showPaths_ = true;
    bool showSelectedPathOnly_ = false;
    bool showThreatZones_ = true;
    bool showGrid_ = true;
};

#endif