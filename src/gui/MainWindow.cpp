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
#include <QItemSelectionModel>
#include <QLineF>
#include <QStringList>
#include <type_traits>
#include <vector>

#include <algorithm>

namespace {

template <typename T, typename = void>
struct HasExitReplayView : std::false_type {};
template <typename T>
struct HasExitReplayView<T, std::void_t<decltype(std::declval<T*>()->exitReplayView())>> : std::true_type {};

template <typename ChartT, typename RecT, typename = void>
struct HasUpdateFromReplayWindow : std::false_type {};
template <typename ChartT, typename RecT>
struct HasUpdateFromReplayWindow<
    ChartT, RecT,
    std::void_t<decltype(std::declval<ChartT*>()->updateFromReplayWindow(
        std::declval<const RecT&>(), std::declval<std::size_t>()))>> : std::true_type {};

template <typename ChartT, typename VecT, typename = void>
struct HasUpdateFromReplayFrames : std::false_type {};
template <typename ChartT, typename VecT>
struct HasUpdateFromReplayFrames<
    ChartT, VecT,
    std::void_t<decltype(std::declval<ChartT*>()->updateFromReplayFrames(
        std::declval<const VecT&>()))>> : std::true_type {};

template <typename ModelT, typename = void>
struct HasRowForUavId : std::false_type {};
template <typename ModelT>
struct HasRowForUavId<
    ModelT,
    std::void_t<decltype(std::declval<const ModelT*>()->rowForUavId(std::declval<int>()))>> : std::true_type {};

template <typename ModelT, typename = void>
struct HasUavIdAtRow : std::false_type {};
template <typename ModelT>
struct HasUavIdAtRow<
    ModelT,
    std::void_t<decltype(std::declval<const ModelT*>()->uavIdAtRow(std::declval<int>()))>> : std::true_type {};

int parseUavIdText(const QString& text) {
    QString cleaned = text.trimmed();
    if (cleaned.startsWith('U', Qt::CaseInsensitive)) {
        cleaned = cleaned.mid(1);
    }
    bool ok = false;
    const int id = cleaned.toInt(&ok);
    return ok ? id : -1;
}

template <typename ModelT>
int findRowForUavId(const ModelT* model, int uavId) {
    if (!model || uavId < 0) return -1;
    if constexpr (HasRowForUavId<ModelT>::value) {
        return model->rowForUavId(uavId);
    } else {
        const int rows = model->rowCount();
        for (int r = 0; r < rows; ++r) {
            if (parseUavIdText(model->index(r, 0).data(Qt::DisplayRole).toString()) == uavId) {
                return r;
            }
        }
        return -1;
    }
}

template <typename ModelT>
int extractUavIdFromRow(const ModelT* model, int row) {
    if (!model || row < 0 || row >= model->rowCount()) return -1;
    if constexpr (HasUavIdAtRow<ModelT>::value) {
        return model->uavIdAtRow(row);
    } else {
        return parseUavIdText(model->index(row, 0).data(Qt::DisplayRole).toString());
    }
}
template <typename ChartT, typename AdapterT>
void applyChartReplayWindow(ChartT* chart, const AdapterT* adapter, std::size_t clamped) {
    using RecorderT = std::decay_t<decltype(adapter->telemetryRecorder())>;
    if constexpr (HasUpdateFromReplayWindow<ChartT, RecorderT>::value) {
        chart->updateFromReplayWindow(adapter->telemetryRecorder(), clamped);
    } else if constexpr (HasUpdateFromReplayFrames<ChartT, std::vector<RecordedFrame>>::value) {
        std::vector<RecordedFrame> frames;
        frames.reserve(clamped + 1);
        for (std::size_t i = 0; i <= clamped; ++i) {
            const auto f = adapter->replayFrameAt(i);
            if (f.has_value()) {
                frames.push_back(*f);
            }
        }
        chart->updateFromReplayFrames(frames);
    } else {
        chart->clear();
        const std::size_t step = std::max<std::size_t>(1, adapter->replayFrameCount() / 500);
        for (std::size_t i = 0; i <= clamped; i += step) {
            const auto f = adapter->replayFrameAt(i);
            if (f.has_value()) {
                chart->updateFromFrame(*f);
            }
        }
        if (clamped % step != 0) {
            const auto lastF = adapter->replayFrameAt(clamped);
            if (lastF.has_value()) {
                chart->updateFromFrame(*lastF);
            }
        }
    }
}

template <typename ChartT>
bool tryChartExitReplayView(ChartT* chart) {
    if constexpr (HasExitReplayView<ChartT>::value) {
        if (chart) {
            QSignalBlocker blocker(chart);
            chart->exitReplayView();
        }
        return true;
    } else {
        (void)chart;
        return false;
    }
}

} // namespace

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
        resetUiStateForNewRun();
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
#else
    mockTelemetryModel_ = new QStandardItemModel(0, 5, this);
    mockTelemetryModel_->setHorizontalHeaderLabels({"ID", "X", "Y", "Hız", "Batarya %"});
    telemetryTable_->setModel(mockTelemetryModel_);
#endif

    connect(telemetryTable_, &QTableView::clicked, this, [this](const QModelIndex& idx) {
        if (!idx.isValid()) return;
#ifdef AEROGRID_HAS_TELEMETRY_QT
        const int uavId = extractUavIdFromRow(telemetryModel_, idx.row());
#else
        const int uavId = extractUavIdFromRow(mockTelemetryModel_, idx.row());
#endif
        if (uavId >= 0) {
            selectUavUnified(uavId);
        }
    });

    if (telemetryTable_ && telemetryTable_->selectionModel()) {
        connect(telemetryTable_->selectionModel(), &QItemSelectionModel::currentRowChanged,
                this, [this](const QModelIndex& current, const QModelIndex&) {
                    if (!current.isValid()) return;
#ifdef AEROGRID_HAS_TELEMETRY_QT
                    const int uavId = extractUavIdFromRow(telemetryModel_, current.row());
#else
                    const int uavId = extractUavIdFromRow(mockTelemetryModel_, current.row());
#endif
                    if (uavId >= 0) {
                        selectUavUnified(uavId);
                    }
                });
    }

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
        if (engine_->isInReplayMode()) {
    statusBar()->showMessage("Replay modunda dünya değiştirilemez. Önce canlı moda geçin.", 3000);
    return;
}
        if (engine_) engine_->setFormation(f);
    });
    connect(controlPanel_, &ControlPanelDock::baseRangeToggled, mapScene_, &TacticalMapScene::setShowBaseRange);
    connect(controlPanel_, &ControlPanelDock::relayRangesToggled, mapScene_, &TacticalMapScene::setShowRelayRanges);
    connect(controlPanel_, &ControlPanelDock::pathsToggled, mapScene_, &TacticalMapScene::setShowPaths);
    connect(controlPanel_, &ControlPanelDock::selectedPathOnlyToggled, mapScene_, &TacticalMapScene::setShowSelectedPathOnly);
    connect(controlPanel_, &ControlPanelDock::threatZonesToggled, mapScene_, &TacticalMapScene::setShowThreatZones);
    connect(controlPanel_, &ControlPanelDock::gridToggled, mapScene_, &TacticalMapScene::setShowGrid);

    connect(mapScene_, &TacticalMapScene::uavSelected, this, [this](int uavId) {
        selectUavUnified(uavId);
    });
    connect(mapScene_, &TacticalMapScene::waypointRequested, this, [this](int id, const QPointF& pt) {
        if (!engine_) return;
        if (engine_->isInReplayMode()) {
    statusBar()->showMessage("Replay modunda dünya değiştirilemez. Önce canlı moda geçin.", 3000);
    return;
}
        try {
            engine_->setTarget(id, pt);
            refreshSnapshot();
        } catch (const std::exception& ex) {
            QMessageBox::warning(this, "Hedef Hatası", QString::fromUtf8(ex.what()));
        }
    });
    connect(mapScene_, &TacticalMapScene::addRadarRequested, this, [this](const QPointF& c, double r) {
        if (!engine_) return;
        if (engine_->isInReplayMode()) {
            statusBar()->showMessage("Replay modunda dünya değiştirilemez. Önce canlı moda geçin.", 3000);
            return;
        }
        try {
            ZoneSnapshot z;
            z.type = ZoneType::Radar;
            z.shape = ZoneShapeType::Circle;
            z.center = c;
            z.radius = r;

            QString overlapWarn;
            if (hasZoneOverlapWithUav(z, overlapWarn)) {
                statusBar()->showMessage(overlapWarn, 4000);
            }

            engine_->addThreat(z);
            refreshSnapshot();
        } catch (const std::exception& ex) {
            QMessageBox::warning(this, "Radar Ekleme Hatası", QString::fromUtf8(ex.what()));
        }
    });

    connect(mapScene_, &TacticalMapScene::addNoFlyRequested, this, [this](const QPointF& c, double r) {
        if (!engine_) return;
        if (engine_->isInReplayMode()) {
            statusBar()->showMessage("Replay modunda dünya değiştirilemez. Önce canlı moda geçin.", 3000);
            return;
        }
        try {
            ZoneSnapshot z;
            z.type = ZoneType::NoFly;
            z.shape = ZoneShapeType::Circle;
            z.center = c;
            z.radius = r;

            QString overlapWarn;
            if (hasZoneOverlapWithUav(z, overlapWarn)) {
                statusBar()->showMessage(overlapWarn, 4000);
            }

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

void MainWindow::resetUiStateForNewRun() {
    selectedUavId_ = -1;
    wasInReplayMode_ = false;
    lastChartReplayIndex_.reset();
    lastLiveChartTimestamp_ = -1.0;

    if (mapScene_) {
        QSignalBlocker blocker(mapScene_);
        mapScene_->setSelectedUavId(-1);
    }
    if (controlPanel_) {
        controlPanel_->updateSelectedUav(nullptr);
        controlPanel_->setActiveMode(InteractionMode::Select);
    }
    if (telemetryTable_ && telemetryTable_->selectionModel()) {
        QSignalBlocker blocker(telemetryTable_->selectionModel());
        telemetryTable_->clearSelection();
    }
#ifdef AEROGRID_HAS_TELEMETRY_QT
    if (chartDashboard_) {
        QSignalBlocker blocker(chartDashboard_);
        chartDashboard_->clear();
    }
#endif
}

bool MainWindow::hasZoneOverlapWithUav(const ZoneSnapshot& zone, QString& warningOut) const {
    if (!engine_) return false;
    const GuiWorldSnapshot snap = engine_->getSnapshot();
    QStringList affected;
    for (const auto& u : snap.uavs) {
        bool inside = false;
        if (zone.shape == ZoneShapeType::Rectangle) {
            inside = zone.rect.contains(u.position);
        } else {
            inside = (QLineF(u.position, zone.center).length() <= zone.radius);
        }
        if (inside) {
            affected.append(QStringLiteral("U%1").arg(u.id));
        }
    }
    if (affected.isEmpty()) return false;
    warningOut = QStringLiteral("Uyarı: Yeni alan şu araçların üstünü kaplıyor: %1")
                     .arg(affected.join(", "));
    return true;
}

void MainWindow::selectUavUnified(int uavId) {
    GuiWorldSnapshot activeSnap;
    bool hasSnap = false;
    if (engine_) {
        if (engine_->isInReplayMode()) {
            const auto replaySnap = engine_->currentReplaySnapshot();
            if (replaySnap.has_value()) {
                activeSnap = *replaySnap;
                hasSnap = true;
            }
        } else {
            activeSnap = engine_->getSnapshot();
            hasSnap = true;
        }
    }

    const GuiUAVSnapshot* selected = nullptr;
    if (hasSnap && uavId >= 0) {
        for (const auto& u : activeSnap.uavs) {
            if (u.id == uavId) {
                selected = &u;
                break;
            }
        }
    }

    selectedUavId_ = selected ? uavId : -1;

    if (mapScene_) {
        QSignalBlocker blocker(mapScene_);
        mapScene_->setSelectedUavId(selectedUavId_);
    }

    if (controlPanel_) {
        controlPanel_->updateSelectedUav(selected);
    }

    if (telemetryTable_ && telemetryTable_->selectionModel()) {
        QSignalBlocker blocker(telemetryTable_->selectionModel());
#ifdef AEROGRID_HAS_TELEMETRY_QT
        const int row = findRowForUavId(telemetryModel_, selectedUavId_);
        if (row >= 0 && telemetryModel_) {
            const QModelIndex idx = telemetryModel_->index(row, 0);
            telemetryTable_->selectionModel()->setCurrentIndex(
                idx, QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
        } else {
            telemetryTable_->clearSelection();
        }
#else
        const int row = findRowForUavId(mockTelemetryModel_, selectedUavId_);
        if (row >= 0 && mockTelemetryModel_) {
            const QModelIndex idx = mockTelemetryModel_->index(row, 0);
            telemetryTable_->selectionModel()->setCurrentIndex(
                idx, QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
        } else {
            telemetryTable_->clearSelection();
        }
#endif
    }

#ifdef AEROGRID_HAS_TELEMETRY_QT
    if (chartDashboard_ && selectedUavId_ >= 0 && chartDashboard_->selectedUavId() != selectedUavId_) {
        QSignalBlocker blocker(chartDashboard_);
        chartDashboard_->selectUav(selectedUavId_);
    }
#endif
}

void MainWindow::bindEngine(ISimulationEngine* engine) {
    engine_ = engine;
    resetUiStateForNewRun();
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
        if (!s.formationStatus.selected.isEmpty()) {
            controlPanel_->setFormationSelection(s.formationStatus.selected);
        }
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

    applyChartReplayWindow(chartDashboard_, adapter, clamped);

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
            if (selectedUavId_ >= 0) {
                selectUavUnified(selectedUavId_);
            }
        }
    } else {
        const GuiWorldSnapshot s = engine_->getSnapshot();
        renderSnapshot(s);

#ifdef AEROGRID_HAS_TELEMETRY_QT
        if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
            if (wasInReplayMode_) {
                if (!tryChartExitReplayView(chartDashboard_)) {
                    const std::size_t count = adapter->replayFrameCount();
                    if (count > 0) {
                        rebuildChartUpToFrame(adapter, count - 1);
                    }
                }
                wasInReplayMode_ = false;
                lastChartReplayIndex_.reset();
            }

            const WorldSnapshot coreSnap = adapter->getCoreSnapshot();
            if (telemetryModel_) telemetryModel_->updateFromSnapshot(coreSnap);
            if (chartDashboard_ &&
                (lastLiveChartTimestamp_ < 0.0 || coreSnap.simTimeSec > lastLiveChartTimestamp_ + 1e-9)) {
                chartDashboard_->updateFromSnapshot(coreSnap);
                lastLiveChartTimestamp_ = coreSnap.simTimeSec;
            }
        }
#else
        wasInReplayMode_ = false;
        lastChartReplayIndex_.reset();
#endif
        if (selectedUavId_ >= 0) {
            selectUavUnified(selectedUavId_);
        }
    }

    syncReplaySlider();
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
        // Hatalı yüklemede çalışan senaryo ve geçmiş korunur
        QMessageBox::warning(this, "Senaryo Hatası", err);
    } else {
        resetUiStateForNewRun();
        refreshSnapshot();
        statusBar()->showMessage("Senaryo yüklendi: " + path, 3000);
    }
}