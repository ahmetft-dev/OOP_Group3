// RadarSweepWidget.cpp
#include "..\..\include\gui\RadarSweepWidget.h"
#include <QPainter>
#include <QConicalGradient>
#include <QtMath>

RadarSweepWidget::RadarSweepWidget(QWidget* parent) : QWidget(parent) {
    setMinimumSize(220, 220);
    connect(&sweepTimer_, &QTimer::timeout, this, [this]() {
        sweepAngle_ = std::fmod(sweepAngle_ + 4.0, 360.0);
        update();
    });
    sweepTimer_.start(33); // ~30 FPS HUD animasyonu
}

void RadarSweepWidget::updateFromSnapshot(const GuiWorldSnapshot& snapshot) {
    snapshot_ = snapshot;
    update();
}

void RadarSweepWidget::setActive(bool active) {
    if (active && !sweepTimer_.isActive()) sweepTimer_.start(33);
    else if (!active && sweepTimer_.isActive()) sweepTimer_.stop();
}

void RadarSweepWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor(10, 18, 28));

    int side = qMin(width(), height()) - 16;
    QPointF center(width() / 2.0, height() / 2.0);
    double r = side / 2.0;

    // 4 konsantrik menzil halkası
    p.setPen(QPen(QColor(34, 197, 94, 110), 1));
    for (int i = 1; i <= 4; ++i) {
        p.drawEllipse(center, r * (i / 4.0), r * (i / 4.0));
    }

    // Yatay ve dikey referans çizgileri
    p.drawLine(QPointF(center.x() - r, center.y()), QPointF(center.x() + r, center.y()));
    p.drawLine(QPointF(center.x(), center.y() - r), QPointF(center.x(), center.y() + r));

    // Tarama kolu (alfa dolgulu sektör)
    QConicalGradient grad(center, -sweepAngle_);
    grad.setColorAt(0.0, QColor(34, 197, 94, 150));
    grad.setColorAt(0.15, QColor(34, 197, 94, 20));
    grad.setColorAt(0.16, QColor(34, 197, 94, 0));
    p.setBrush(grad);
    p.setPen(Qt::NoPen);
    p.drawEllipse(center, r, r);

    // İHA noktaları
    if (snapshot_.width > 0 && snapshot_.height > 0) {
        p.setBrush(QColor(74, 222, 128));
        for (const auto& u : snapshot_.uavs) {
            double nx = (u.position.x() / snapshot_.width) * 2.0 - 1.0;
            double ny = (u.position.y() / snapshot_.height) * 2.0 - 1.0;
            QPointF blip(center.x() + nx * r * 0.9, center.y() + ny * r * 0.9);
            p.drawEllipse(blip, 3.0, 3.0);
        }
    }
    p.setPen(QColor(148, 163, 184));
    p.setFont(QFont("Segoe UI", 8));
    p.drawText(rect().adjusted(6, 4, -6, -4), Qt::AlignTop | Qt::AlignLeft,
                QStringLiteral("Filo Görünümü (Harita Konumları)"));
}