#include "..\..\include\gui\MainWindow.h"
#include <QToolBar>
#include <QDockWidget>
#include <QStatusBar>
#include <QFileDialog>
#include <QMessageBox>
#include <QVBoxLayout>
#include <QLabel>

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("AeroGrid - Tactical Command GUI");
    resize(1280, 820);
    applyDarkTheme();
    setupUi();

    connect(&simTimer_, &QTimer::timeout, this, &MainWindow::onSimulationTick);
    simTimer_.start(50); // dt = 0.05s (20 adım/saniye)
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
        if (engine_) { engine_->start(); radarWidget_->setActive(true); statusBar()->showMessage("Simülasyon çalışıyor."); }
    });
    connect(actPause, &QAction::triggered, this, [this]() {
        if (engine_) { engine_->pause(); radarWidget_->setActive(false); statusBar()->showMessage("Simülasyon duraklatıldı."); }
    });
    connect(actReset, &QAction::triggered, this, [this]() {
        if (engine_) { engine_->reset(); refreshSnapshot(); statusBar()->showMessage("Simülasyon sıfırlandı."); }
    });

    // Merkez: Taktik Harita
    mapScene_ = new TacticalMapScene(this);
    mapView_ = new TacticalMapView(mapScene_, this);
    setCentralWidget(mapView_);

    // Sağ Dock: Radar HUD + Kontrol Paneli
    auto* rightDock = new QDockWidget("Radar HUD & Kontrol", this);
    auto* rightContainer = new QWidget(rightDock);
    auto* rightLayout = new QVBoxLayout(rightContainer);
    radarWidget_ = new RadarSweepWidget(rightContainer);
    controlPanel_ = new ControlPanelDock(rightContainer);
    rightLayout->addWidget(radarWidget_);
    rightLayout->addWidget(controlPanel_);
    rightDock->setWidget(rightContainer);
    addDockWidget(Qt::RightDockWidgetArea, rightDock);

    // Alt Dock: Telemetri Tablosu (Üye 4 entegrasyon alanı)
    auto* bottomDock = new QDockWidget("UAV Telemetri & Replay (Üye 4)", this);
    auto* bottomContainer = new QWidget(bottomDock);
    auto* bottomLayout = new QVBoxLayout(bottomContainer);

    telemetryTable_ = new QTableView(bottomContainer);
    mockTelemetryModel_ = new QStandardItemModel(0, 5, this);
    mockTelemetryModel_->setHorizontalHeaderLabels({"ID", "X", "Y", "Hız", "Batarya %"});
    telemetryTable_->setModel(mockTelemetryModel_);
    telemetryTable_->setMaximumHeight(160);

    replaySlider_ = new QSlider(Qt::Horizontal, this); // bottomWidget yoksa this kalabilir
replaySlider_->setRange(0, 0);
replaySlider_->setEnabled(false);
bottomLayout->addWidget(replaySlider_); // kendi alt dock layout değişkeninin adını kullan

connect(replaySlider_, &QSlider::sliderPressed, this, [this]() {
    isScrubbingReplay_ = true;
    if (engine_ && engine_->isRunning()) {
        engine_->pause();
        if (radarWidget_) radarWidget_->setActive(false);
    }
});

connect(replaySlider_, &QSlider::sliderReleased, this, [this]() {
    isScrubbingReplay_ = false;
});

connect(replaySlider_, &QSlider::valueChanged, this, &MainWindow::onReplaySliderChanged);

    bottomLayout->addWidget(telemetryTable_);
    bottomLayout->addWidget(new QLabel("Replay Zaman Çizelgesi:", bottomContainer));
    bottomLayout->addWidget(replaySlider_);
    bottomDock->setWidget(bottomContainer);
    addDockWidget(Qt::BottomDockWidgetArea, bottomDock);

    // Sinyal-Slot Bağlantıları
    connect(controlPanel_, &ControlPanelDock::modeChanged, this, [this](InteractionMode m) {
        mapScene_->setInteractionMode(m);
        mapView_->setInteractionMode(m);
    });
    connect(controlPanel_, &ControlPanelDock::zoneRadiusChanged, mapScene_, &TacticalMapScene::setDefaultZoneRadius);
    connect(controlPanel_, &ControlPanelDock::formationChanged, this, [this](const QString& f) {
        if (engine_) engine_->setFormation(f);
    });

    connect(mapScene_, &TacticalMapScene::uavSelected, this, [this](int id) {
        selectedUavId_ = id;
        refreshSnapshot();
    });
    connect(mapScene_, &TacticalMapScene::waypointRequested, this, [this](int id, const QPointF& pt) {
        if (engine_) { engine_->setTarget(id, pt); refreshSnapshot(); }
    });
    connect(mapScene_, &TacticalMapScene::addRadarRequested, this, [this](const QPointF& c, double r) {
        if (engine_) { engine_->addThreat({0, ZoneType::Radar, c, r}); refreshSnapshot(); }
    });
    connect(mapScene_, &TacticalMapScene::addNoFlyRequested, this, [this](const QPointF& c, double r) {
        if (engine_) { engine_->addNoFlyZone({0, ZoneType::NoFly, c, r}); refreshSnapshot(); }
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
    refreshSnapshot();
}

void MainWindow::onSimulationTick() {
    if (!engine_) return;
    if (engine_->isRunning()) {
        engine_->step(0.05);
        refreshSnapshot();
    }
}


void MainWindow::updateTelemetryPlaceholder(const GuiWorldSnapshot& s) {
    mockTelemetryModel_->setRowCount(s.uavs.size());
    for (int i = 0; i < s.uavs.size(); ++i) {
        const auto& u = s.uavs[i];
        mockTelemetryModel_->setItem(i, 0, new QStandardItem(QString("U%1").arg(u.id)));
        mockTelemetryModel_->setItem(i, 1, new QStandardItem(QString::number(u.position.x(), 'f', 1)));
        mockTelemetryModel_->setItem(i, 2, new QStandardItem(QString::number(u.position.y(), 'f', 1)));
        mockTelemetryModel_->setItem(i, 3, new QStandardItem(QString::number(u.speed, 'f', 1)));
        mockTelemetryModel_->setItem(i, 4, new QStandardItem(QString::number(u.battery, 'f', 1)));
    }
}

void MainWindow::onLoadJson() {
    QString path = QFileDialog::getOpenFileName(this, "Senaryo JSON Seç", "", "JSON Files (*.json)");
    if (path.isEmpty() || !engine_) return;
    QString err;
    if (!engine_->loadScenario(path, err)) {
        QMessageBox::warning(this, "Senaryo Hatası", err);
    } else {
        refreshSnapshot();
        statusBar()->showMessage("Senaryo yüklendi: " + path, 3000);
    }
}
void MainWindow::renderSnapshot(const GuiWorldSnapshot& s) {
    if (mapScene_) mapScene_->renderWorld(s);
    if (radarWidget_) radarWidget_->updateFromSnapshot(s);
    updateTelemetryPlaceholder(s);

    if (controlPanel_) {
        const GuiUAVSnapshot* selected = nullptr;
        for (const auto& u : s.uavs) {
            if (u.id == selectedUavId_) {
                selected = &u;
                break;
            }
        }
        controlPanel_->updateSelectedUav(selected);
    }
}

void MainWindow::resetReplayHistory() {
    replayHistory_.clear();
    if (replaySlider_) {
        QSignalBlocker blocker(replaySlider_);
        replaySlider_->setRange(0, 0);
        replaySlider_->setValue(0);
        replaySlider_->setEnabled(false);
    }
}

void MainWindow::refreshSnapshot() {
    if (!engine_) return;
    const GuiWorldSnapshot s = engine_->getSnapshot();
    renderSnapshot(s);

    // İlk kareyi veya simülasyon çalışırken yeni kareleri kaydet
    if (!isScrubbingReplay_ && (replayHistory_.isEmpty() || engine_->isRunning())) {
        if (replayHistory_.size() >= 3000) {
            replayHistory_.pop_front();
        }
        replayHistory_.push_back(s);

        if (replaySlider_) {
            QSignalBlocker blocker(replaySlider_);
            const int lastIdx = replayHistory_.size() - 1;
            replaySlider_->setEnabled(lastIdx > 0);
            replaySlider_->setRange(0, lastIdx);
            replaySlider_->setValue(lastIdx);
        }
    }
}

void MainWindow::onReplaySliderChanged(int index) {
    if (index < 0 || index >= replayHistory_.size()) return;
    renderSnapshot(replayHistory_[index]);
}