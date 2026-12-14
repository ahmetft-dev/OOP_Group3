#pragma once

#include "ParkingSpot.h"

#include <QRectF>
#include <QString>
#include <QVector>
#include <QWidget>

class QMouseEvent;
class QPaintEvent;
class QKeyEvent;

// A purpose-built, top-down parking plan. It draws data read from the model;
// it never decides whether a vehicle is permitted to park or charge.
class LotCanvas final : public QWidget {
    Q_OBJECT
public:
    struct Bay {
        int id = 0;
        SpotType type = SpotType::Car;
        QString plate;
        bool occupied = false;
        bool charging = false;
    };

    explicit LotCanvas(QWidget* parent = nullptr);
    void setBays(const QVector<Bay>& bays);
    void setSelectedSpot(int id);

signals:
    void spotSelected(int id);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;

private:
    QRectF bayRect(int index) const;
    QRectF drawingBounds() const;
    QString bayType(const Bay& bay) const;

    QVector<Bay> bays_;
    int selectedId_ = 1;
};
