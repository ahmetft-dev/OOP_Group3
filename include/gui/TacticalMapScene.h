#ifndef AEROGRID_TACTICAL_MAP_H
#define AEROGRID_TACTICAL_MAP_H

#include <QGraphicsEllipseItem>
#include <QGraphicsRectItem>
#include <QGraphicsScene>
#include <QGraphicsSimpleTextItem>
#include <QHash>

#include "gui/PathGraphicsItem.h"
#include "gui/SimulationTypes.h"
#include "gui/ThreatZoneItem.h"
#include "gui/UAVGraphicsItem.h"

class QKeyEvent;

class TacticalMapScene : public QGraphicsScene {
    Q_OBJECT
public:
    explicit TacticalMapScene(QObject* parent = nullptr);

    void renderWorld(const GuiWorldSnapshot& snapshot);
    void setInteractionMode(InteractionMode mode);
    InteractionMode interactionMode() const { return mode_; }
    void setSelectedUavId(int uavId);
    void setDefaultZoneRadius(double radius) { defaultZoneRadius_ = radius; }
    void cancelDrawingPreview();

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
    void addObstacleRequested(const ObstacleSnapshot& obstacle);
    void statusMessage(const QString& msg);

protected:
    void drawBackground(QPainter* painter, const QRectF& rect) override;
    void mousePressEvent(QGraphicsSceneMouseEvent* event) override;
    void mouseMoveEvent(QGraphicsSceneMouseEvent* event) override;
    void mouseReleaseEvent(QGraphicsSceneMouseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;

private:
    bool isPointStrictlyInsideMap(const QPointF& pt) const;

    InteractionMode mode_ = InteractionMode::Select;
    int selectedUavId_ = -1;
    double defaultZoneRadius_ = 75.0;

<<<<<<< HEAD
    bool drawingObstacle_ = false;
    QPointF drawStartPos_;
    QGraphicsRectItem* previewRectItem_ = nullptr;
    QGraphicsEllipseItem* previewCircleItem_ = nullptr;

    struct ObstacleVisual {
        ZoneShapeType shape = ZoneShapeType::Rectangle;
        QAbstractGraphicsShapeItem* item = nullptr;
    };

=======
>>>>>>> origin/main
    QHash<int, UAVGraphicsItem*> uavItems_;
    QHash<int, PathGraphicsItem*> pathItems_;
    QHash<int, ThreatZoneItem*> zoneItems_;
    QHash<int, QGraphicsRectItem*> obstacleItems_;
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