// ControlPanelDock.cpp
#include "gui/ControlPanelDock.h"
#include <QVBoxLayout>
#include <QPushButton>
#include <QSignalBlocker>
#include <QGroupBox>
#include <QCheckBox>

ControlPanelDock::ControlPanelDock(QWidget* parent) : QWidget(parent) {
    auto* layout = new QVBoxLayout(this);

    auto* modeBox = new QGroupBox("Etkileşim Modları", this);
    auto* layerGroup = new QGroupBox("Harita Katmanları", this);
    auto* layerLayout = new QVBoxLayout(layerGroup);

    auto* baseRangeCb = new QCheckBox("Üs Menzili", layerGroup);
    auto* relayRangeCb = new QCheckBox("Relay Menzilleri", layerGroup);
    auto* pathsCb = new QCheckBox("Planlanan Rotalar", layerGroup);
    auto* selectedPathCb = new QCheckBox("Sadece Seçili İHA Rotası", layerGroup);
    auto* zonesCb = new QCheckBox("Tehdit Bölgeleri (Radar / No-Fly)", layerGroup);
    auto* gridCb = new QCheckBox("Arka Plan Izgarası", layerGroup);

    auto* modeLayout = new QVBoxLayout(modeBox);
    activeModeLabel_ = new QLabel("Aktif Mod: Select", modeBox);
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
    modeLayout->addWidget(activeModeLabel_);

    baseRangeCb->setChecked(true);
    relayRangeCb->setChecked(true);
    pathsCb->setChecked(true);
    selectedPathCb->setChecked(false);
    zonesCb->setChecked(true);
    gridCb->setChecked(true);

    layerLayout->addWidget(baseRangeCb);
    layerLayout->addWidget(relayRangeCb);
    layerLayout->addWidget(pathsCb);
    layerLayout->addWidget(selectedPathCb);
    layerLayout->addWidget(zonesCb);
    layerLayout->addWidget(gridCb);

    

    connect(btnSelect, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::Select); });
    connect(btnPan, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::Pan); });
    connect(btnWaypoint, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::SetWaypoint); });
    connect(btnRadar, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::AddRadar); });
    connect(btnNoFly, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::AddNoFly); });
    connect(baseRangeCb, &QCheckBox::toggled, this, &ControlPanelDock::baseRangeToggled);
    connect(relayRangeCb, &QCheckBox::toggled, this, &ControlPanelDock::relayRangesToggled);
    connect(pathsCb, &QCheckBox::toggled, this, [this, selectedPathCb](bool checked) {
        selectedPathCb->setEnabled(checked);
        emit pathsToggled(checked);
    });
    connect(selectedPathCb, &QCheckBox::toggled, this, &ControlPanelDock::selectedPathOnlyToggled);
    connect(zonesCb, &QCheckBox::toggled, this, &ControlPanelDock::threatZonesToggled);
    connect(gridCb, &QCheckBox::toggled, this, &ControlPanelDock::gridToggled);

    auto* paramBox = new QGroupBox("Görev Parametreleri", this);
    auto* paramLayout = new QVBoxLayout(paramBox);
    formationCombo_ = new QComboBox(this);
    formationCombo_->addItems({"None", "V-Formation", "Circle"});

    formationStatusLabel_ = new QLabel("Seçilen: None · Aktif değil", this);
    formationStatusLabel_->setWordWrap(true);

    radiusSpin_ = new QDoubleSpinBox(this);
    radiusSpin_->setRange(20.0, 250.0);
    radiusSpin_->setValue(75.0);
    radiusSpin_->setSuffix(" m");

    paramLayout->addWidget(new QLabel("Formasyon:", this));
    paramLayout->addWidget(formationCombo_);
    paramLayout->addWidget(formationStatusLabel_);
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
    layout->addWidget(layerGroup);
    layout->addWidget(paramBox);
    layout->addWidget(infoBox);
    layout->addStretch();
}

void ControlPanelDock::updateFormationStatus(const GuiFormationStatus& status, bool hasStatus) {
    if (!formationStatusLabel_) return;
    if (!hasStatus) {
        formationStatusLabel_->setText(
            QString("Seçilen: %1 · Durum kaydı yok").arg(status.selected));
        return;
    }

    QString text = QString("Seçilen: %1").arg(status.selected);
    if (status.applied == "None") {
        text += " · Aktif değil";
    } else {
        QStringList memberStrs;
        for (int id : status.members) {
            memberStrs.append(QString("U%1").arg(id));
        }
        text += QString(" · Uygulanan: %1 (%2)")
                    .arg(status.applied)
                    .arg(memberStrs.isEmpty() ? "-" : memberStrs.join(", "));
    }
    if (!status.reason.isEmpty()) {
        text += QString(" · %1").arg(status.reason);
    }
    formationStatusLabel_->setText(text);
}

void ControlPanelDock::updateSelectedUav(const GuiUAVSnapshot* uav) {
    if (!uav) {
        uavInfoLabel_->setText("İHA seçilmedi.");
        return;
    }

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
        return "Unknown";
    };

    QStringList lines;
    lines << QString("ID: U%1").arg(uav->id);
    lines << QString("Konum: (%1, %2)").arg(uav->position.x(), 0, 'f', 1).arg(uav->position.y(), 0, 'f', 1);
    lines << QString("Hız: %1 m/s | Batarya: %2%").arg(uav->speed, 0, 'f', 1).arg(uav->battery, 0, 'f', 1);
    if (uav->landedAtBase) {
        lines << QString("İrtifa: 0 m (Landed at base)");
    } else {
        lines << (uav->altitudeIsEstimated
                      ? QString("Görsel İrtifa: %1 m").arg(uav->altitude, 0, 'f', 0)
                      : QString("İrtifa: %1 m").arg(uav->altitude, 0, 'f', 0));
    }
    const QString modeText = uav->landedAtBase
        ? QStringLiteral("Landed at base")
        : QString::fromUtf8(modeStr(uav->mode));
    lines << QString("Mod: %1 | İletişim: %2").arg(modeText, QString::fromUtf8(commStr(uav->comm)));

    if (uav->hasCargoInfo) {
        lines << QString("Kargo: %1").arg(uav->cargoDelivered ? "Teslim edildi" : "Taşınıyor");
    }
    if (uav->hasRelayAssignment) {
        lines << QString("Röle Hizmeti: U%1").arg(uav->relayAssignedUavId);
    }
    if (uav->hasPatrolIndex) {
        lines << QString("Devriye Noktası: #%1").arg(uav->patrolWaypointIndex + 1);
    }
    if (!uav->routeIssue.isEmpty()) {
        lines << QString("Rota Uyarısı: %1").arg(uav->routeIssue);
    }
    if (!uav->emergencyReason.isEmpty()) {
        lines << QString("Acil Durum: %1").arg(uav->emergencyReason);
    }
    uavInfoLabel_->setText(lines.join("\n"));
}

void ControlPanelDock::setFormationSelection(const QString& formation) {
    if (!formationCombo_) return;
    QSignalBlocker blocker(formationCombo_);
    const int idx = formationCombo_->findText(formation, Qt::MatchFixedString);
    if (idx >= 0) {
        formationCombo_->setCurrentIndex(idx);
    } else {
        formationCombo_->setCurrentText(formation);
    }
}

void ControlPanelDock::setActiveMode(InteractionMode mode) {
    if (!activeModeLabel_) return;
    const char* name = "Select";
    switch (mode) {
        case InteractionMode::Select:      name = "Select"; break;
        case InteractionMode::Pan:         name = "Pan"; break;
        case InteractionMode::SetWaypoint: name = "Waypoint"; break;
        case InteractionMode::AddRadar:    name = "Radar Ekle"; break;
        case InteractionMode::AddNoFly:    name = "No-Fly Ekle"; break;
    }
    activeModeLabel_->setText(QString("Aktif Mod: %1").arg(name));
}

