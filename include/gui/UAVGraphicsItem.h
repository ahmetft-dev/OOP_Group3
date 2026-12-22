// UAVGraphicsItem.h
#ifndef AEROGRID_UAV_GRAPHICS_ITEM_H
#define AEROGRID_UAV_GRAPHICS_ITEM_H
#include <QGraphicsItem>
#include "SimulationTypes.h"

class UAVGraphicsItem : public QGraphicsItem {
public:
    explicit UAVGraphicsItem(int id, QGraphicsItem* parent = nullptr);

    int uavId() const { return snapshot_.id; }
    void updateFromSnapshot(const GuiUAVSnapshot& s);

    QRectF boundingRect() const override;
    void paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget) override;

private:
    GuiUAVSnapshot snapshot_;
};

#endif