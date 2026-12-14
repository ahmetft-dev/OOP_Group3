#include "LotCanvas.h"
#include "Theme.h"

#include <QColor>
#include <QFont>
#include <QFontDatabase>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <QtGlobal>

#include <algorithm>

namespace {
constexpr qreal designWidth = 930.0;
constexpr qreal designHeight = 555.0;
constexpr int columns = 6;

QColor typeAccent(SpotType type) {
    switch (type) {
        case SpotType::Car: return QColor(ParkTheme::slate);
        case SpotType::Motorcycle: return QColor(ParkTheme::rust);
        case SpotType::Electric: return QColor(ParkTheme::ice);
    }
    return QColor(ParkTheme::slate);
}

QFont uiFont(int size, QFont::Weight weight = QFont::Normal) {
    QFont font = QFontDatabase::systemFont(QFontDatabase::GeneralFont);
    font.setPointSize(size);
    font.setWeight(weight);
    return font;
}
}

LotCanvas::LotCanvas(QWidget* parent) : QWidget(parent) {
    setObjectName("lotCanvas");
    setMinimumSize(600, 405);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setAccessibleName("Interactive parking bay plan");
    setToolTip("Select a bay by clicking it or using the arrow keys.");
}

void LotCanvas::setBays(const QVector<Bay>& bays) {
    bays_ = bays;
    update();
}

void LotCanvas::setSelectedSpot(int id) {
    selectedId_ = id;
    update();
}

QRectF LotCanvas::drawingBounds() const {
    const qreal scale = std::min((width() - 18.0) / designWidth,
                                 (height() - 18.0) / designHeight);
    const qreal useScale = std::max(qreal(0.1), scale);
    const qreal w = designWidth * useScale;
    const qreal h = designHeight * useScale;
    return QRectF((width() - w) / 2.0, (height() - h) / 2.0, w, h);
}

QRectF LotCanvas::bayRect(int index) const {
    const int row = index / columns;
    const int col = index % columns;
    return QRectF(40.0 + col * 143.0, row == 0 ? 80.0 : 333.0, 126.0, 148.0);
}

QString LotCanvas::bayType(const Bay& bay) const {
    switch (bay.type) {
        case SpotType::Car: return "CAR";
        case SpotType::Motorcycle: return "MOTO";
        case SpotType::Electric: return "EV";
    }
    return "OTHER";
}

void LotCanvas::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.fillRect(rect(), QColor("#E9EFF3"));

    const QRectF bounds = drawingBounds();
    p.translate(bounds.topLeft());
    p.scale(bounds.width() / designWidth, bounds.height() / designHeight);

    p.setPen(QColor("#617181"));
    p.setFont(uiFont(12, QFont::DemiBold));
    p.drawText(QRectF(40, 24, 340, 25), Qt::AlignVCenter, "01   /   GROUND FLOOR");

    p.setPen(QColor("#617181"));
    p.setFont(uiFont(11));
    p.drawText(QRectF(600, 24, 285, 25), Qt::AlignVCenter | Qt::AlignRight,
               "NORTH LOT     -     12 BAYS");

    // Lane and directional markings are represented as an architectural plan,
    // rather than as a grid of generic dashboard cards.
    p.fillRect(QRectF(28, 245, 874, 74), QColor("#D8E2E9"));
    p.setPen(QPen(QColor("#A2B4C3"), 1.25));
    for (int x = 70; x < 850; x += 74) p.drawLine(x, 282, x + 34, 282);
    p.setPen(QColor("#45586C"));
    p.setFont(uiFont(12, QFont::DemiBold));
    p.drawText(QRectF(40, 263, 210, 28), Qt::AlignVCenter, "DRIVE AISLE");
    QPolygonF arrow;
    arrow << QPointF(779, 273) << QPointF(798, 282) << QPointF(779, 291);
    p.setPen(QPen(QColor("#45586C"), 2.0));
    p.setBrush(Qt::NoBrush);
    p.drawPolyline(arrow);
    p.drawLine(744, 282, 796, 282);

    for (int i = 0; i < bays_.size(); ++i) {
        const Bay& bay = bays_[i];
        const QRectF r = bayRect(i);
        const QColor accent = typeAccent(bay.type);
        const bool selected = bay.id == selectedId_;
        const QColor background = selected ? QColor("#FFFFFF") :
            (bay.occupied ? QColor("#E3EAF0") : QColor("#F8FAFC"));

        p.setBrush(background);
        p.setPen(QPen(selected ? QColor("#1A2730") : QColor("#BBC9D4"), selected ? 2.75 : 1.25));
        p.drawRoundedRect(r, 2.5, 2.5);

        p.fillRect(QRectF(r.left() + 1.4, r.top() + 1.4, r.width() - 2.8, 5.5),
                   bay.charging ? QColor(ParkTheme::orange) : accent);

        p.setPen(QColor("#617181"));
        p.setFont(uiFont(11, QFont::DemiBold));
        p.drawText(QRectF(r.left() + 12, r.top() + 17, 80, 19),
                   Qt::AlignLeft | Qt::AlignVCenter, bayType(bay));

        p.setPen(QColor("#1A2730"));
        p.setFont(uiFont(26, QFont::Bold));
        p.drawText(QRectF(r.left() + 10, r.top() + 41, r.width() - 20, 40),
                   Qt::AlignLeft | Qt::AlignVCenter,
                   QString("%1").arg(bay.id, 2, 10, QChar('0')));

        if (bay.occupied) {
            p.setPen(QColor("#1A2730"));
            p.setFont(uiFont(12, QFont::DemiBold));
            p.drawText(QRectF(r.left() + 10, r.top() + 89, r.width() - 20, 23),
                       Qt::AlignLeft | Qt::AlignVCenter, bay.plate);
        } else {
            p.setPen(QColor("#95A5B4"));
            p.setFont(uiFont(12));
            p.drawText(QRectF(r.left() + 10, r.top() + 89, r.width() - 20, 23),
                       Qt::AlignLeft | Qt::AlignVCenter, "—");
        }

        p.setPen(bay.charging ? QColor("#A63E1B") : QColor("#617181"));
        p.setFont(uiFont(10, QFont::DemiBold));
        p.drawText(QRectF(r.left() + 10, r.bottom() - 27, r.width() - 18, 18),
                   Qt::AlignLeft | Qt::AlignVCenter,
                   bay.charging ? "CHARGING" : (bay.occupied ? "OCCUPIED" : "AVAILABLE"));

        if (selected) {
            p.setPen(QPen(QColor("#1A2730"), 2.5));
            p.drawLine(QPointF(r.right() - 18, r.top() + 16), QPointF(r.right() - 10, r.top() + 16));
            p.drawLine(QPointF(r.right() - 10, r.top() + 16), QPointF(r.right() - 10, r.top() + 24));
        }
    }

    p.setPen(QColor("#617181"));
    p.setFont(uiFont(11));
    p.drawText(QRectF(40, 504, 700, 22), Qt::AlignVCenter,
               "BAY TYPES     C   STANDARD      M   MOTORCYCLE      E   ELECTRIC");
    p.drawText(QRectF(680, 504, 205, 22), Qt::AlignVCenter | Qt::AlignRight,
               "PLAN / NOT TO SCALE");
}

void LotCanvas::mousePressEvent(QMouseEvent* event) {
    const QRectF bounds = drawingBounds();
    if (!bounds.contains(event->pos())) {
        QWidget::mousePressEvent(event);
        return;
    }
    const QPointF local((event->pos().x() - bounds.left()) * designWidth / bounds.width(),
                        (event->pos().y() - bounds.top()) * designHeight / bounds.height());
    for (int i = 0; i < bays_.size(); ++i) {
        if (bayRect(i).contains(local)) {
            setFocus(Qt::MouseFocusReason);
            emit spotSelected(bays_[i].id);
            event->accept();
            return;
        }
    }
    QWidget::mousePressEvent(event);
}

void LotCanvas::keyPressEvent(QKeyEvent* event) {
    if (bays_.isEmpty()) return QWidget::keyPressEvent(event);
    int index = 0;
    for (int i = 0; i < bays_.size(); ++i) {
        if (bays_[i].id == selectedId_) { index = i; break; }
    }
    int target = index;
    switch (event->key()) {
        case Qt::Key_Left: target = std::max(0, index - 1); break;
        case Qt::Key_Right: target = std::min(static_cast<int>(bays_.size()) - 1, index + 1); break;
        case Qt::Key_Up: target = std::max(0, index - columns); break;
        case Qt::Key_Down: target = std::min(static_cast<int>(bays_.size()) - 1, index + columns); break;
        default: return QWidget::keyPressEvent(event);
    }
    emit spotSelected(bays_[target].id);
    event->accept();
}
