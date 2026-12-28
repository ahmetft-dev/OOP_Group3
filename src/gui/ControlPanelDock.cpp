#include "gui/ControlPanelDock.h"

#include <QCheckBox>
#include <QGroupBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QGridLayout>
#include <QVBoxLayout>

ControlPanelDock::ControlPanelDock(QWidget* parent) : QWidget(parent) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(4, 4, 4, 4);
    layout->setSpacing(6);
    auto* modeBox = new QGroupBox("Etkileşim Modları", this);
    auto* layerGroup = new QGroupBox("Harita Katmanları", this);
    auto* layerLayout = new QVBoxLayout(layerGroup);
    layerLayout->setContentsMargins(6, 6, 6, 6);
    layerLayout->setSpacing(3);

    auto* baseRangeCb = new QCheckBox("Üs Menzili", layerGroup);
    auto* relayRangeCb = new QCheckBox("Relay Menzilleri", layerGroup);
    auto* pathsCb = new QCheckBox("Planlanan Rotalar", layerGroup);
    auto* selectedPathCb = new QCheckBox("Sadece Seçili İHA Rotası", layerGroup);
    auto* zonesCb = new QCheckBox("Tehdit Bölgeleri (Radar / No-Fly)", layerGroup);
    auto* gridCb = new QCheckBox("Arka Plan Izgarası", layerGroup);

    auto* modeLayout = new QGridLayout(modeBox);
    modeLayout->setContentsMargins(6, 6, 6, 6);
    modeLayout->setSpacing(4);
    activeModeLabel_ = new QLabel("Aktif Mod: Select", modeBox);
    auto* btnSelect = new QPushButton("Seç (Select)", this);
    auto* btnPan = new QPushButton("Kaydır (Pan)", this);
    auto* btnWaypoint = new QPushButton("Hedef Ata (Waypoint)", this);
    auto* btnRadar = new QPushButton("Radar Ekle", this);
    auto* btnNoFly = new QPushButton("No-Fly Ekle", this);
    auto* btnObsCircle = new QPushButton("Engel Ekle (Daire)", this);
    auto* btnObsRect = new QPushButton("Engel Ekle (Dikdörtgen)", this);
    auto* btnAddUav = new QPushButton("İHA Ekle (Uçuş Öncesi)", this);
    modeLayout->addWidget(btnSelect, 0, 0); modeLayout->addWidget(btnPan, 0, 1);
    modeLayout->addWidget(btnWaypoint, 1, 0); modeLayout->addWidget(btnRadar, 1, 1);
    modeLayout->addWidget(btnNoFly, 2, 0); modeLayout->addWidget(btnObsCircle, 2, 1);
    modeLayout->addWidget(btnObsRect, 3, 0); modeLayout->addWidget(btnAddUav, 3, 1);
    modeLayout->addWidget(activeModeLabel_, 4, 0, 1, 2);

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
    connect(btnObsCircle, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::AddObstacleCircle); });
    connect(btnObsRect, &QPushButton::clicked, this, [this]() { emit modeChanged(InteractionMode::AddObstacleRect); });
    connect(btnAddUav, &QPushButton::clicked, this, &ControlPanelDock::addUavRequested);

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
    paramLayout->setContentsMargins(6, 6, 6, 6);
    paramLayout->setSpacing(4);
    formationCombo_ = new QComboBox(this);
    formationCombo_->addItems({"None", "V-Formation", "Circle"});
<<<<<<< HEAD

    formationStatusLabel_ = new QLabel("Seçilen: None · Aktif değil", this);
    formationStatusLabel_->setWordWrap(true);

    relaySummaryLabel_ = new QLabel("Röle / Bekleme: Kayıt yok", this);
    relaySummaryLabel_->setWordWrap(true);

=======
>>>>>>> origin/main
    radiusSpin_ = new QDoubleSpinBox(this);
    radiusSpin_->setRange(20.0, 250.0);
    radiusSpin_->setValue(75.0);
    radiusSpin_->setSuffix(" m");

    paramLayout->addWidget(new QLabel("Formasyon:", this));
    paramLayout->addWidget(formationCombo_);
<<<<<<< HEAD
    paramLayout->addWidget(formationStatusLabel_);
    paramLayout->addWidget(relaySummaryLabel_);
    paramLayout->addWidget(new QLabel("Bölge / Engel Yarıçapı:", this));
=======
    paramLayout->addWidget(new QLabel("Bölge Yarıçapı:", this));
>>>>>>> origin/main
    paramLayout->addWidget(radiusSpin_);

    connect(formationCombo_, &QComboBox::currentTextChanged, this, &ControlPanelDock::formationChanged);
    connect(radiusSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &ControlPanelDock::zoneRadiusChanged);

    auto* infoBox = new QGroupBox("Seçili İHA Bilgisi", this);
    auto* infoLayout = new QVBoxLayout(infoBox);
    infoLayout->setContentsMargins(6, 6, 6, 6);
    infoLayout->setSpacing(4);
    uavInfoLabel_ = new QLabel("İHA seçilmedi.", this);
    uavInfoLabel_->setWordWrap(true);
    infoLayout->addWidget(uavInfoLabel_);

    layout->addWidget(modeBox);
    layout->addWidget(layerGroup);
    layout->addWidget(paramBox);
    layout->addWidget(infoBox);
    layout->addStretch();
}

<<<<<<< HEAD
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

void ControlPanelDock::updateRelaySummary(const GuiWorldSnapshot& world) {
    if (!relaySummaryLabel_) return;
    if (!world.hasRelayReport && world.waitingUavIds.isEmpty()) {
        relaySummaryLabel_->setText("Röle / Bekleme: Bu karede rapor yok");
        return;
    }

    QStringList parts;
    if (!world.waitingUavIds.isEmpty()) {
        QStringList waitStrs;
        for (int id : world.waitingUavIds) {
            waitStrs << QString("U%1").arg(id);
        }
        parts << QString("Bekleyen: %1").arg(waitStrs.join(", "));
    }

    if (world.hasRelayReport) {
        QStringList activeSvc;
        for (const auto& r : world.relayReport.relays) {
            if (r.providingService && r.hasAssignedUav) {
                activeSvc << QString("U%1->U%2").arg(r.relayUavId).arg(r.assignedUavId);
            }
        }
        if (!activeSvc.isEmpty()) {
            parts << QString("Aktif Röle Hizmeti: %1").arg(activeSvc.join(", "));
        }
        if (!world.relayReport.unserved.isEmpty()) {
            QStringList unservedStrs;
            for (const auto& u : world.relayReport.unserved) {
                unservedStrs << (u.reason.isEmpty()
                    ? QString("U%1").arg(u.uavId)
                    : QString("U%1 (%2)").arg(u.uavId).arg(u.reason));
            }
            parts << QString("Hizmet Alamayan: %1").arg(unservedStrs.join(", "));
        }
    }

    relaySummaryLabel_->setText(parts.isEmpty()
        ? QStringLiteral("Röle / Bekleme: Normal")
        : parts.join(" · "));
}

void ControlPanelDock::updateSelectedUav(const GuiUAVSnapshot* uav, const GuiWorldSnapshot* world) {
=======
void ControlPanelDock::updateSelectedUav(const GuiUAVSnapshot* uav) {
>>>>>>> origin/main
    if (!uav) {
        uavInfoLabel_->setText("İHA seçilmedi.");
        return;
    }
<<<<<<< HEAD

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

    // Düşük batarya ve bağlantı kaybı birlikte uyarısı (G4)
    QStringList alerts;
    if (uav->battery < 25.0) {
        alerts << QStringLiteral("Düşük Batarya");
    }
    if (uav->comm == GuiCommStatus::Disconnected) {
        alerts << QStringLiteral("Bağlantı Yok");
    }
    if (!alerts.isEmpty()) {
        lines << QString("Uyarı: %1").arg(alerts.join(" + "));
    }

    if (uav->hasCargoInfo) {
        lines << QString("Kargo: %1").arg(uav->cargoDelivered ? "Teslim edildi" : "Taşınıyor");
    }
    if (uav->hasRelayAssignment) {
        lines << QString("Atanan İHA: U%1").arg(uav->relayAssignedUavId);
    }

    if (world && world->hasRelayReport) {
        for (const auto& r : world->relayReport.relays) {
            if (r.relayUavId == uav->id) {
                if (r.providingService) {
                    lines << QString("Röle Hizmeti: Aktif (U%1)").arg(r.assignedUavId);
                } else if (r.roleArrived) {
                    lines << QStringLiteral("Röle Hizmeti: Konumda (aktif değil)");
                }
                break;
            }
        }
        for (const auto& un : world->relayReport.unserved) {
            if (un.uavId == uav->id) {
                lines << QString("Bağlantı Durumu: Hizmet alamıyor (%1)")
                             .arg(un.reason.isEmpty() ? QStringLiteral("Neden yok") : un.reason);
                break;
            }
        }
    }
    if (world && world->waitingUavIds.contains(uav->id)) {
        lines << QStringLiteral("Durum: Beklemede (Waiting)");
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
=======
    uavInfoLabel_->setText(
        QString("ID: U%1\nKonum: (%2, %3)\nHız: %4 m/s\nBatarya: %5%")
            .arg(uav->id)
            .arg(uav->position.x(), 0, 'f', 1)
            .arg(uav->position.y(), 0, 'f', 1)
            .arg(uav->speed, 0, 'f', 1)
            .arg(uav->battery, 0, 'f', 1));
>>>>>>> origin/main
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
        case InteractionMode::Select:            name = "Select"; break;
        case InteractionMode::Pan:               name = "Pan"; break;
        case InteractionMode::SetWaypoint:       name = "Waypoint"; break;
        case InteractionMode::AddRadar:          name = "Radar Ekle"; break;
        case InteractionMode::AddNoFly:          name = "No-Fly Ekle"; break;
        case InteractionMode::AddObstacleCircle: name = "Engel (Daire)"; break;
        case InteractionMode::AddObstacleRect:   name = "Engel (Dikdörtgen)"; break;
    }
    activeModeLabel_->setText(QString("Aktif Mod: %1").arg(name));
}