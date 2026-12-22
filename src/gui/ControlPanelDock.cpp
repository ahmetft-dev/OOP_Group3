// ControlPanelDock.cpp
#include "..\..\include\gui\ControlPanelDock.h"
#include <QVBoxLayout>
#include <QPushButton>
#include <QSignalBlocker>
#include <QGroupBox>

ControlPanelDock::ControlPanelDock(QWidget* parent) : QWidget(parent) {
    auto* layout = new QVBoxLayout(this);

    auto* modeBox = new QGroupBox("Etkileşim Modları", this);
    auto* modeLayout = new QVBoxLayout(modeBox);
    auto* btnSelect = new QPushButton("Seç (Select)", this);
    auto* btnPan = new QPushButton("Kaydır (Pan)", this);
    auto* btnWaypoint = new QPushButton("Hedef Ata (Waypoint)", this);
    auto* btnRadar = new QPushButton("Radar Ekle", this);
    auto* btnNoFly = new QPushButton("No-Fly Ekle", this);

    modeLayout->addWidget(btnSelect);
    modeLayout->addWidget(btnPan);
    modeLayout->addWidget(btnWaypoint);
    modeLayout->addWidget(btnRadar);
    modeLayout->addWidget(btnNoFly);

    connect(btnSelect, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::Select); });
    connect(btnPan, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::Pan); });
    connect(btnWaypoint, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::SetWaypoint); });
    connect(btnRadar, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::AddRadar); });
    connect(btnNoFly, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::AddNoFly); });

    auto* paramBox = new QGroupBox("Görev Parametreleri", this);
    auto* paramLayout = new QVBoxLayout(paramBox);
    formationCombo_ = new QComboBox(this);
    formationCombo_->addItems({"None", "V-Formation", "Circle"});
    radiusSpin_ = new QDoubleSpinBox(this);
    radiusSpin_->setRange(20.0, 250.0);
    radiusSpin_->setValue(75.0);
    radiusSpin_->setSuffix(" m");

    paramLayout->addWidget(new QLabel("Formasyon:", this));
    paramLayout->addWidget(formationCombo_);
    paramLayout->addWidget(new QLabel("Bölge Yarıçapı:", this));
    paramLayout->addWidget(radiusSpin_);

    connect(formationCombo_, &QComboBox::currentTextChanged, this, &ControlPanelDock::formationChanged);
    connect(radiusSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &ControlPanelDock::zoneRadiusChanged);

    auto* infoBox = new QGroupBox("Seçili İHA Bilgisi", this);
    auto* infoLayout = new QVBoxLayout(infoBox);
    uavInfoLabel_ = new QLabel("İHA seçilmedi.", this);
    uavInfoLabel_->setWordWrap(true);
    infoLayout->addWidget(uavInfoLabel_);

    layout->addWidget(modeBox);
    layout->addWidget(paramBox);
    layout->addWidget(infoBox);
    layout->addStretch();
}

void ControlPanelDock::updateSelectedUav(const GuiUAVSnapshot* uav) {
    if (!uav) {
        uavInfoLabel_->setText("İHA seçilmedi.");
        return;
    }
    uavInfoLabel_->setText(
        QString("ID: U%1\nKonum: (%2, %3)\nHız: %4 m/s\nBatarya: %5%")
            .arg(uav->id)
            .arg(uav->position.x(), 0, 'f', 1)
            .arg(uav->position.y(), 0, 'f', 1)
            .arg(uav->speed, 0, 'f', 1)
            .arg(uav->battery, 0, 'f', 1));
}
void ControlPanelDock::setFormationSelection(const QString& formation) {
    if (!formationCombo_) return;
    const int idx = formationCombo_->findText(formation);
    if (idx < 0 || formationCombo_->currentIndex() == idx) return;
    QSignalBlocker blocker(formationCombo_);
    formationCombo_->setCurrentIndex(idx);
}