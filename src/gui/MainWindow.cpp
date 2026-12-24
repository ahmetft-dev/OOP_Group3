#include "gui/MainWindow.h"
#include "gui/CoreEngineAdapter.h"

#include <QDockWidget>
#include <QFileDialog>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QTabWidget>
#include <QToolBar>
#include <QVBoxLayout>

#include <algorithm>

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("AeroGrid - Tactical Command GUI");
    resize(1280, 820);
    applyDarkTheme();
    setupUi();

    connect(&simTimer_, &QTimer::timeout, this, &MainWindow::onSimulationTick);
    simTimer_.start(50);
}

void MainWindow::applyDarkTheme() {
    setStyleSheet(R"(
        QMainWindow, QWidget { background-color: #0f172a; color: #e2e8f0; font-family: Segoe UI; }
        QToolBar { background-color: #1e293b; border-bottom: 1px solid #334155; spacing: 6px; padding: 4px; }
        QPushButton { background-color: #1e293b; border: 1px solid #475569; padding: 6px 10px; border-radius: 4px; }
        QPushButton:hover { background-color: #334155; }
        QGroupBox { border: 1px solid #334155; border-radius: 4px; margin-top: 8px; padding-top: 8px; font-weight: bold; }
        QTableView { background-color: #0f172a; gridline-color: #334155; }
        QHeaderView::section { background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; padding: 4px; }
        QTabWidget::pane { border: 1px solid #334155; }
        QTabBar::tab { background-color: #1e293b; color: #e2e8f0; padding: 6px 12px; border: 1px solid #334155; }
        QTabBar::tab:selected { background-color: #334155; }
    )");
}

void MainWindow::setupUi() {
    // Toolbar
    auto* tb = addToolBar("Controls");
    auto* actLoad = tb->addAction("Load JSON");
    auto* actStart = tb->addAction("START");
    auto* actPause = tb->addAction("PAUSE");
    auto* actReset = tb->addAction("RESET");

    connect(actLoad, &QAction::triggered, this, &MainWindow::onLoadJson);
    connect(actStart, &QAction::triggered, this, [this]() {
    if (!engine_) return;
    engine_->exitReplayMode();
    engine_->start();
    refreshSnapshot();
    statusBar()->showMessage("Simülasyon çalışıyor.");
});
connect(actPause, &QAction::triggered, this, [this]() {
    if (!engine_) return;
    engine_->pause();
    refreshSnapshot();
    statusBar()->showMessage("Simülasyon duraklatıldı.");
});
connect(actReset, &QAction::triggered, this, [this]() {
    if (!engine_) return;
    engine_->reset();
    wasInReplayMode_ = false;
    lastChartReplayIndex_.reset();
#ifdef AEROGRID_HAS_TELEMETRY_QT
    if (chartDashboard_) chartDashboard_->clear();
#endif
    refreshSnapshot();
    statusBar()->showMessage("Simülasyon sıfırlandı.");
});

    // Merkez: Taktik Harita
    mapScene_ = new TacticalMapScene(this);
    mapView_ = new TacticalMapView(mapScene_, this);
    setCentralWidget(mapView_);

    // Sağ alt köşeyi sağ dock'a ver (Grafikler aşağı kadar tam boy uzasın)
    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);

    // Sağ Dock: Radar HUD + Sekmeli Kontrol / Grafikler
    auto* rightDock = new QDockWidget("Filo Görünümü & Kontrol", this);
    auto* rightContainer = new QWidget(rightDock);
    rightContainer->setMinimumWidth(340);
    auto* rightLayout = new QVBoxLayout(rightContainer);
    rightLayout->setContentsMargins(6, 6, 6, 6);
    rightLayout->setSpacing(6);

    radarWidget_ = new RadarSweepWidget(rightContainer);
    controlPanel_ = new ControlPanelDock(rightContainer);
    
    rightLayout->addWidget(radarWidget_);

#ifdef AEROGRID_HAS_TELEMETRY_QT
    chartDashboard_ = new ChartDashboard(rightContainer);
    auto* rightTabs = new QTabWidget(rightContainer);
    rightTabs->addTab(controlPanel_, "Kontrol");
    rightTabs->addTab(chartDashboard_, "Grafikler");
    rightLayout->addWidget(rightTabs, 1);

    connect(chartDashboard_, &ChartDashboard::uavSelectionChanged, this, [this](int uavId) {
        selectedUavId_ = uavId;
        refreshSnapshot();
    });
#else
    rightLayout->addWidget(controlPanel_, 1);
#endif

    rightDock->setWidget(rightContainer);
    addDockWidget(Qt::RightDockWidgetArea, rightDock);

    // Alt Dock: Telemetri Tablosu + Replay
    auto* bottomDock = new QDockWidget("UAV Telemetri & Replay", this);
    auto* bottomContainer = new QWidget(bottomDock);
    auto* bottomLayout = new QVBoxLayout(bottomContainer);
    bottomLayout->setContentsMargins(6, 6, 6, 6);
    bottomLayout->setSpacing(6);

    telemetryTable_ = new QTableView(bottomContainer);
    telemetryTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    telemetryTable_->setSelectionMode(QAbstractItemView::SingleSelection);
    telemetryTable_->horizontalHeader()->setStretchLastSection(true);
    telemetryTable_->setMinimumHeight(210);

#ifdef AEROGRID_HAS_TELEMETRY_QT
    telemetryModel_ = new TelemetryTableModel(this);
    telemetryTable_->setModel(telemetryModel_);

    connect(telemetryTable_, &QTableView::clicked, this, [this](const QModelIndex& idx) {
        if (!telemetryModel_) return;
        const int uavId = telemetryModel_->uavIdAtRow(idx.row());
        if (uavId >= 0) {
            selectedUavId_ = uavId;
            if (mapScene_) mapScene_->setSelectedUavId(uavId);
            if (chartDashboard_) chartDashboard_->selectUav(uavId);
            refreshSnapshot();
        }
    });
#else
    mockTelemetryModel_ = new QStandardItemModel(0, 5, this);
    mockTelemetryModel_->setHorizontalHeaderLabels({"ID", "X", "Y", "Hız", "Batarya %"});
    telemetryTable_->setModel(mockTelemetryModel_);
#endif

    bottomLayout->addWidget(telemetryTable_, 1);
    bottomLayout->addWidget(new QLabel("Replay Zaman Çizelgesi:", bottomContainer));

    replaySlider_ = new QSlider(Qt::Horizontal, bottomContainer);
    replaySlider_->setRange(0, 0);
    replaySlider_->setEnabled(false);
    bottomLayout->addWidget(replaySlider_);

    bottomDock->setWidget(bottomContainer);
    addDockWidget(Qt::BottomDockWidgetArea, bottomDock);
    resizeDocks({bottomDock}, {270}, Qt::Vertical);

    connect(replaySlider_, &QSlider::sliderPressed, this, [this]() {
    if (!engine_) return;
    if (engine_->enterReplayMode()) {
        engine_->seekReplay(static_cast<std::size_t>(std::max(0, replaySlider_->value())));
        refreshSnapshot();
        statusBar()->showMessage("Replay modu aktif.");
    }
});
    connect(replaySlider_, &QSlider::valueChanged, this, &MainWindow::onReplaySliderChanged);

    // Sinyal-Slot Bağlantıları
    connect(controlPanel_, &ControlPanelDock::modeChanged, this, [this](InteractionMode m) {
        mapScene_->setInteractionMode(m);
        mapView_->setInteractionMode(m);
        controlPanel_->setActiveMode(m);
    statusBar()->showMessage(QString("Etkileşim modu değiştirildi."), 2000);
});
    connect(controlPanel_, &ControlPanelDock::zoneRadiusChanged, mapScene_, &TacticalMapScene::setDefaultZoneRadius);
    connect(controlPanel_, &ControlPanelDock::formationChanged, this, [this](const QString& f) {
        if (engine_) engine_->setFormation(f);
    });
    connect(controlPanel_, &ControlPanelDock::baseRangeToggled, mapScene_, &TacticalMapScene::setShowBaseRange);
    connect(controlPanel_, &ControlPanelDock::relayRangesToggled, mapScene_, &TacticalMapScene::setShowRelayRanges);
    connect(controlPanel_, &ControlPanelDock::pathsToggled, mapScene_, &TacticalMapScene::setShowPaths);
    connect(controlPanel_, &ControlPanelDock::selectedPathOnlyToggled, mapScene_, &TacticalMapScene::setShowSelectedPathOnly);
    connect(controlPanel_, &ControlPanelDock::threatZonesToggled, mapScene_, &TacticalMapScene::setShowThreatZones);
    connect(controlPanel_, &ControlPanelDock::gridToggled, mapScene_, &TacticalMapScene::setShowGrid);

    connect(mapScene_, &TacticalMapScene::uavSelected, this, [this](int id) {
        selectedUavId_ = id;
#ifdef AEROGRID_HAS_TELEMETRY_QT
        if (chartDashboard_) chartDashboard_->selectUav(id);
#endif
        refreshSnapshot();
    });
    connect(mapScene_, &TacticalMapScene::waypointRequested, this, [this](int id, const QPointF& pt) {
        if (!engine_) return;
        try {
            engine_->setTarget(id, pt);
            refreshSnapshot();
        } catch (const std::exception& ex) {
            QMessageBox::warning(this, "Hedef Hatası", QString::fromUtf8(ex.what()));
        }
    });
    connect(mapScene_, &TacticalMapScene::addRadarRequested, this, [this](const QPointF& c, double r) {
        if (!engine_) return;
        try {
            ZoneSnapshot z;
            z.type = ZoneType::Radar;
            z.shape = ZoneShapeType::Circle;
            z.center = c;
            z.radius = r;
            engine_->addThreat(z);
            refreshSnapshot();
        } catch (const std::exception& ex) {
            QMessageBox::warning(this, "Radar Ekleme Hatası", QString::fromUtf8(ex.what()));
        }
    });
    connect(mapScene_, &TacticalMapScene::addNoFlyRequested, this, [this](const QPointF& c, double r) {
        if (!engine_) return;
        try {
            ZoneSnapshot z;
            z.type = ZoneType::NoFly;
            z.shape = ZoneShapeType::Circle;
            z.center = c;
            z.radius = r;
            engine_->addNoFlyZone(z);
            refreshSnapshot();
        } catch (const std::exception& ex) {
            QMessageBox::warning(this, "No-Fly Ekleme Hatası", QString::fromUtf8(ex.what()));
        }
    });
    connect(mapScene_, &TacticalMapScene::statusMessage, statusBar(), [this](const QString& m) {
        statusBar()->showMessage(m, 3000);
    });
    connect(mapView_, &TacticalMapView::mouseWorldPositionChanged, this, [this](const QPointF& pt) {
        statusBar()->showMessage(QString("Dünya Koordinatı: (%1, %2)").arg(pt.x(), 0, 'f', 1).arg(pt.y(), 0, 'f', 1));
    });
}

void MainWindow::bindEngine(ISimulationEngine* engine) {
    engine_ = engine;
    wasInReplayMode_ = false;
    lastChartReplayIndex_.reset();
#ifdef AEROGRID_HAS_TELEMETRY_QT
    if (chartDashboard_) chartDashboard_->clear();
#endif
    refreshSnapshot();
}

void MainWindow::onSimulationTick() {
    if (!engine_) return;
    if (engine_->isRunning()) {
        engine_->step(0.05);
        refreshSnapshot();
    }
}

void MainWindow::updateTelemetryFallback(const GuiWorldSnapshot& s) {
#ifndef AEROGRID_HAS_TELEMETRY_QT
    if (!mockTelemetryModel_) return;
    mockTelemetryModel_->setRowCount(s.uavs.size());
    for (int i = 0; i < s.uavs.size(); ++i) {
        const auto& u = s.uavs[i];
        mockTelemetryModel_->setItem(i, 0, new QStandardItem(QString("U%1").arg(u.id)));
        mockTelemetryModel_->setItem(i, 1, new QStandardItem(QString::number(u.position.x(), 'f', 1)));
        mockTelemetryModel_->setItem(i, 2, new QStandardItem(QString::number(u.position.y(), 'f', 1)));
        mockTelemetryModel_->setItem(i, 3, new QStandardItem(QString::number(u.speed, 'f', 1)));
        mockTelemetryModel_->setItem(i, 4, new QStandardItem(QString::number(u.battery, 'f', 1)));
    }
#else
    (void)s;
#endif
}

void MainWindow::renderSnapshot(const GuiWorldSnapshot& s) {
    if (mapScene_) mapScene_->renderWorld(s);
    if (radarWidget_) radarWidget_->updateFromSnapshot(s);
    updateTelemetryFallback(s);

    if (controlPanel_) {
        const GuiUAVSnapshot* selected = nullptr;
        for (const auto& u : s.uavs) {
            if (u.id == selectedUavId_) {
                selected = &u;
                break;
            }
        }
        controlPanel_->updateSelectedUav(selected);
        controlPanel_->updateFormationStatus(s.formationStatus, s.hasFormationStatus);
    }
}

void MainWindow::syncReplaySlider() {
    if (!engine_ || !replaySlider_) return;
    const std::size_t count = engine_->replayFrameCount();
    QSignalBlocker blocker(replaySlider_);
    if (count <= 1) {
        replaySlider_->setEnabled(false);
        replaySlider_->setRange(0, 0);
        replaySlider_->setValue(0);
    } else {
        const int lastIdx = static_cast<int>(count - 1);
        replaySlider_->setEnabled(true);
        replaySlider_->setRange(0, lastIdx);
        if (engine_->isInReplayMode()) {
            const int curIdx = std::clamp(static_cast<int>(engine_->currentReplayIndex()), 0, lastIdx);
            replaySlider_->setValue(curIdx);
        } else {
            replaySlider_->setValue(lastIdx);
        }
    }
}

void MainWindow::rebuildChartUpToFrame(const CoreEngineAdapter* adapter, std::size_t targetIdx) {
#ifdef AEROGRID_HAS_TELEMETRY_QT
    if (!chartDashboard_ || !adapter) return;
    const std::size_t count = adapter->replayFrameCount();
    if (count == 0) return;
    const std::size_t clamped = std::min(targetIdx, count - 1);

    const int prevSelected = (selectedUavId_ >= 0) ? selectedUavId_ : chartDashboard_->selectedUavId();
    QSignalBlocker blocker(chartDashboard_);
    chartDashboard_->clear();

    const std::size_t step = std::max<std::size_t>(1, clamped / 120);
    for (std::size_t i = 0; i <= clamped; i += step) {
        const auto f = adapter->replayFrameAt(i);
        if (f.has_value()) {
            chartDashboard_->updateFromFrame(*f);
        }
    }
    if (clamped % step != 0) {
        const auto lastF = adapter->replayFrameAt(clamped);
        if (lastF.has_value()) {
            chartDashboard_->updateFromFrame(*lastF);
        }
    }
    if (prevSelected >= 0) {
        chartDashboard_->selectUav(prevSelected);
    }
#else
    (void)adapter;
    (void)targetIdx;
#endif
}

void MainWindow::refreshSnapshot() {
    if (!engine_) return;

    const bool inReplay = engine_->isInReplayMode();
    if (radarWidget_) {
        radarWidget_->setActive(engine_->isRunning() && !inReplay);
    }

    if (inReplay) {
        wasInReplayMode_ = true;
        const auto replaySnap = engine_->currentReplaySnapshot();
        if (replaySnap.has_value()) {
            renderSnapshot(*replaySnap);
#ifdef AEROGRID_HAS_TELEMETRY_QT
            if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
                const auto frame = adapter->currentReplayFrame();
                if (frame.has_value() && telemetryModel_) {
                    telemetryModel_->updateFromFrame(*frame);
                }
                const std::size_t idx = adapter->currentReplayIndex();
                if (!lastChartReplayIndex_.has_value() || *lastChartReplayIndex_ != idx) {
                    rebuildChartUpToFrame(adapter, idx);
                    lastChartReplayIndex_ = idx;
                }
            }
#endif
        }
    } else {
        const GuiWorldSnapshot s = engine_->getSnapshot();
        renderSnapshot(s);

#ifdef AEROGRID_HAS_TELEMETRY_QT
        if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
            if (wasInReplayMode_) {
                const std::size_t count = adapter->replayFrameCount();
                if (count > 0) {
                    rebuildChartUpToFrame(adapter, count - 1);
                }
                wasInReplayMode_ = false;
                lastChartReplayIndex_.reset();
            }
            const WorldSnapshot coreSnap = adapter->getCoreSnapshot();
            if (telemetryModel_) telemetryModel_->updateFromSnapshot(coreSnap);
            if (chartDashboard_) chartDashboard_->updateFromSnapshot(coreSnap);
        }
#else
        wasInReplayMode_ = false;
        lastChartReplayIndex_.reset();
#endif
    }

    syncReplaySlider();
    if (controlPanel_) {
        if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
            controlPanel_->setFormationSelection(adapter->currentFormation());
        }
    }
}

void MainWindow::onReplaySliderChanged(int index) {
    if (!engine_ || index < 0) return;
    if (!engine_->seekReplay(static_cast<std::size_t>(index))) return;
    refreshSnapshot();
}

void MainWindow::onLoadJson() {
    QString path = QFileDialog::getOpenFileName(this, "Senaryo JSON Seç", "data/scenarios", "JSON Files (*.json)");
    if (path.isEmpty() || !engine_) return;
    QString err;
    if (!engine_->loadScenario(path, err)) {
        QMessageBox::warning(this, "Senaryo Hatası", err);
    } else {
        wasInReplayMode_ = false;
        lastChartReplayIndex_.reset();
#ifdef AEROGRID_HAS_TELEMETRY_QT
        if (chartDashboard_) chartDashboard_->clear();
#endif
        refreshSnapshot();
        statusBar()->showMessage("Senaryo yüklendi: " + path, 3000);
    }
}