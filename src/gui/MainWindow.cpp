#include "gui/MainWindow.h"
#include "gui/CoreEngineAdapter.h"
#include "gui/AddUavDialog.h"

#include <QComboBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QItemSelectionModel>
#include <QLabel>
#include <QLineF>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QStringList>
#include <QTabWidget>
#include <QToolBar>
#include <QFrame>
#include <QScrollArea>
#include <QVBoxLayout>
<<<<<<< HEAD
#include <algorithm>
#include <type_traits>
#include <vector>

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
void applyChartReplayWindow(ChartT* chart,
                            const AdapterT* adapter,
                            std::size_t clamped,
                            const std::optional<std::size_t>& prevIdx) {
    using RecorderT = std::decay_t<decltype(adapter->telemetryRecorder())>;
    if constexpr (HasUpdateFromReplayWindow<ChartT, RecorderT>::value) {
        (void)prevIdx;
        chart->updateFromReplayWindow(adapter->telemetryRecorder(), clamped);
    } else if constexpr (HasUpdateFromReplayFrames<ChartT, std::vector<RecordedFrame>>::value) {
        (void)prevIdx;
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
        const std::size_t total = adapter->replayFrameCount();
        const std::size_t step = std::max<std::size_t>(1, total / 500);
        // Tek adım ileri oynatmada tüm geçmişi sıfırlayıp tekrar kopyalama
        if (step == 1 && prevIdx.has_value() && clamped == *prevIdx + 1) {
            const auto f = adapter->replayFrameAt(clamped);
            if (f.has_value()) {
                chart->updateFromFrame(*f);
                return;
            }
        }

        chart->clear();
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


namespace aerogrid_altitude_sync {
template <typename U> auto getRecordId(const U& u, int) -> decltype(u.id) { return u.id; }
template <typename U> auto getRecordId(const U& u, long) -> decltype(u.uavId) { return u.uavId; }
template <typename T> auto applyGuiAltitudes(T& c, const QVector<GuiUAVSnapshot>& g, int) -> decltype(c.uavs, void()) {
    for (auto& cu : c.uavs) if (cu.altitude <= 0.0) {
        const int cid = static_cast<int>(getRecordId(cu, 0));
        for (const auto& gu : g) if (gu.id == cid && gu.altitude > 0.0) { cu.altitude = gu.altitude; break; }
    }
}
template <typename T> auto applyGuiAltitudes(T& c, const QVector<GuiUAVSnapshot>& g, long) -> decltype(c.snapshot.uavs, void()) { applyGuiAltitudes(c.snapshot, g, 0); }
template <typename T> void applyGuiAltitudes(T&, const QVector<GuiUAVSnapshot>&, ...) {}
} // namespace aerogrid_altitude_sync
MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent),
      simTimer_(this) {
=======

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
>>>>>>> origin/main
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
    auto* tb = addToolBar("Controls");
    auto* actLoad = tb->addAction("Load JSON");
    auto* actStart = tb->addAction("START (Canlı)");
    auto* actPause = tb->addAction("PAUSE");
    auto* actReset = tb->addAction("RESET");

    connect(actLoad, &QAction::triggered, this, &MainWindow::onLoadJson);
    connect(actStart, &QAction::triggered, this, [this]() {
        if (!engine_) return;
<<<<<<< HEAD
        stepErrorReported_ = false;
        engine_->clearLastError();
        engine_->exitReplayMode();
        engine_->start();
        refreshSnapshot();
        statusBar()->showMessage("Canlı simülasyon çalışıyor.");
=======
        engine_->exitReplayMode();
        engine_->start();
        radarWidget_->setActive(true);
        statusBar()->showMessage("Simülasyon çalışıyor.");
>>>>>>> origin/main
    });
    connect(actPause, &QAction::triggered, this, [this]() {
        if (!engine_) return;
        engine_->pause();
<<<<<<< HEAD
        engine_->pauseReplay();
        refreshSnapshot();
=======
        radarWidget_->setActive(false);
>>>>>>> origin/main
        statusBar()->showMessage("Simülasyon duraklatıldı.");
    });
    connect(actReset, &QAction::triggered, this, [this]() {
        if (!engine_) return;
        engine_->reset();
<<<<<<< HEAD
        if (!engine_->lastCommandSucceeded() && !engine_->lastError().isEmpty()) {
            QMessageBox::warning(this, "Sıfırlama Hatası", engine_->lastError());
            return;
        }
        resetUiStateForNewRun();
=======
#ifdef AEROGRID_HAS_TELEMETRY_QT
        if (chartDashboard_) chartDashboard_->clear();
#endif
        radarWidget_->setActive(false);
>>>>>>> origin/main
        refreshSnapshot();
        statusBar()->showMessage("Simülasyon sıfırlandı.");
    });

    // Merkez: Taktik Harita
    mapScene_ = new TacticalMapScene(this);
    mapView_ = new TacticalMapView(mapScene_, this);
    setCentralWidget(mapView_);

    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);

    // Sağ Dock: Radar HUD + Sekmeli Kontrol / Grafikler
    auto* rightDock = new QDockWidget("Radar HUD & Kontrol", this);
    auto* rightContainer = new QWidget(rightDock);
    rightContainer->setMinimumWidth(340);
    auto* rightLayout = new QVBoxLayout(rightContainer);
    rightLayout->setContentsMargins(6, 6, 6, 6);
    rightLayout->setSpacing(6);

    radarWidget_ = new RadarSweepWidget(rightContainer);
    controlPanel_ = new ControlPanelDock(rightContainer);

    rightLayout->addWidget(radarWidget_);

auto* controlScroll = new QScrollArea(rightContainer);
    controlScroll->setWidgetResizable(true);
    controlScroll->setFrameShape(QFrame::NoFrame);
    controlScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    controlScroll->setWidget(controlPanel_);
#ifdef AEROGRID_HAS_TELEMETRY_QT
    chartDashboard_ = new ChartDashboard(rightContainer);
    auto* rightTabs = new QTabWidget(rightContainer);
    rightTabs->addTab(controlScroll, "Kontrol");
    rightTabs->addTab(chartDashboard_, "Grafikler");
    rightLayout->addWidget(rightTabs, 1);

    connect(chartDashboard_, &ChartDashboard::uavSelectionChanged, this, [this](int uavId) {
        selectUavUnified(uavId);
    });
#else
    rightLayout->addWidget(controlScroll, 1);
#endif

    rightDock->setWidget(rightContainer);
    addDockWidget(Qt::RightDockWidgetArea, rightDock);

    // Alt Dock: Telemetri Tablosu + Replay Kontrolleri
    auto* bottomDock = new QDockWidget("UAV Telemetri & Replay", this);
    auto* bottomContainer = new QWidget(bottomDock);
    auto* bottomLayout = new QVBoxLayout(bottomContainer);
    bottomLayout->setContentsMargins(6, 6, 6, 6);
    bottomLayout->setSpacing(6);

    telemetryTable_ = new QTableView(bottomContainer);
    telemetryTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    telemetryTable_->setSelectionMode(QAbstractItemView::SingleSelection);
    telemetryTable_->horizontalHeader()->setStretchLastSection(true);
    telemetryTable_->setMinimumHeight(180);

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

    auto* replayBar = new QHBoxLayout();
    replayPrevBtn_ = new QPushButton("|<", bottomContainer);
    replayPlayPauseBtn_ = new QPushButton("Replay Oynat", bottomContainer);
    replayNextBtn_ = new QPushButton(">|", bottomContainer);
    replaySpeedCombo_ = new QComboBox(bottomContainer);
    replaySpeedCombo_->addItem("0.5x", 0.5);
    replaySpeedCombo_->addItem("1x", 1.0);
    replaySpeedCombo_->addItem("2x", 2.0);
    replaySpeedCombo_->addItem("4x", 4.0);
    replaySpeedCombo_->setCurrentIndex(1);
    replayLiveBtn_ = new QPushButton("Canlıya Dön", bottomContainer);
    replayTimeLabel_ = new QLabel("Canlı: 0.0 s (0 kare)", bottomContainer);

    replayPrevBtn_->setToolTip("Önceki kayıt karesi");
    replayNextBtn_->setToolTip("Sonraki kayıt karesi");
    replayPlayPauseBtn_->setToolTip("Geçmiş kaydı oynat / duraklat (canlı motor ilerlemez)");
    replayLiveBtn_->setToolTip("Replay modundan çık ve canlı duruma dön");

    replayBar->addWidget(replayPrevBtn_);
    replayBar->addWidget(replayPlayPauseBtn_);
    replayBar->addWidget(replayNextBtn_);
    replayBar->addWidget(replaySpeedCombo_);
    replayBar->addWidget(replayLiveBtn_);
    replayBar->addSpacing(8);
    replayBar->addWidget(replayTimeLabel_, 1);
    bottomLayout->addLayout(replayBar);

    replaySlider_ = new QSlider(Qt::Horizontal, bottomContainer);
    replaySlider_->setRange(0, 0);
    replaySlider_->setEnabled(false);
    bottomLayout->addWidget(replaySlider_);

    bottomDock->setWidget(bottomContainer);
    addDockWidget(Qt::BottomDockWidgetArea, bottomDock);
    resizeDocks({bottomDock}, {270}, Qt::Vertical);

<<<<<<< HEAD
    connect(replayPrevBtn_, &QPushButton::clicked, this, [this]() {
        if (!engine_) return;
        if (engine_->stepReplayBackward()) {
            refreshSnapshot();
        }
    });
    connect(replayNextBtn_, &QPushButton::clicked, this, [this]() {
        if (!engine_) return;
        if (engine_->stepReplayForward()) {
            refreshSnapshot();
        }
    });
    connect(replayPlayPauseBtn_, &QPushButton::clicked, this, [this]() {
        if (!engine_) return;
        if (engine_->isReplayPlaying()) {
            engine_->pauseReplay();
            statusBar()->showMessage("Replay duraklatıldı.", 2000);
        } else {
            engine_->playReplay();
            statusBar()->showMessage("Replay oynatılıyor.", 2000);
        }
        refreshSnapshot();
    });
    connect(replaySpeedCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (!engine_ || idx < 0) return;
        const double spd = replaySpeedCombo_->itemData(idx).toDouble();
        if (spd > 0.0) {
            engine_->setReplaySpeed(spd);
        }
    });
    connect(replayLiveBtn_, &QPushButton::clicked, this, [this]() {
        if (!engine_) return;
        if (engine_->isInReplayMode()) {
            engine_->exitReplayMode();
            refreshSnapshot();
            statusBar()->showMessage("Canlı görünüme dönüldü.", 2500);
        }
    });

    connect(replaySlider_, &QSlider::sliderPressed, this, [this]() {
        if (!engine_) return;
        engine_->pauseReplay();
        if (engine_->enterReplayMode()) {
            engine_->seekReplay(static_cast<std::size_t>(std::max(0, replaySlider_->value())));
            refreshSnapshot();
            statusBar()->showMessage("Replay modu aktif.");
        }
=======
    connect(replaySlider_, &QSlider::sliderPressed, this, [this]() {
        if (!engine_) return;
        engine_->enterReplayMode();
        if (radarWidget_) radarWidget_->setActive(false);
        statusBar()->showMessage("Replay modu aktif.");
>>>>>>> origin/main
    });
    connect(replaySlider_, &QSlider::valueChanged, this, &MainWindow::onReplaySliderChanged);

    // Sinyal-Slot Bağlantıları
    connect(controlPanel_, &ControlPanelDock::modeChanged, this, [this](InteractionMode m) {
        mapScene_->setInteractionMode(m);
        mapView_->setInteractionMode(m);
        controlPanel_->setActiveMode(m);
        statusBar()->showMessage(QStringLiteral("Etkileşim modu değiştirildi."), 2000);
    });
    connect(controlPanel_, &ControlPanelDock::zoneRadiusChanged, mapScene_, &TacticalMapScene::setDefaultZoneRadius);
    connect(controlPanel_, &ControlPanelDock::addUavRequested, this, &MainWindow::onAddUav);
    connect(controlPanel_, &ControlPanelDock::formationChanged, this, [this](const QString& f) {
        if (!engine_) return;
        if (engine_->isInReplayMode()) {
            // Görünüm ve combo eski Replay değerine geri dönsün (G2)
            const auto rs = engine_->currentReplaySnapshot();
            if (rs.has_value() && controlPanel_) {
                controlPanel_->setFormationSelection(rs->formationStatus.selected);
            }
            statusBar()->showMessage("Replay modunda formasyon değiştirilemez. Önce canlı moda geçin.", 3000);
            return;
        }
        engine_->setFormation(f);
        if (!engine_->lastCommandSucceeded()) {
            statusBar()->showMessage(engine_->lastError(), 4000);
            if (controlPanel_) {
                controlPanel_->setFormationSelection(engine_->getSnapshot().formationStatus.selected);
            }
            return;
        }
        refreshSnapshot();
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
        engine_->setTarget(id, pt);
        if (!engine_->lastCommandSucceeded()) {
            statusBar()->showMessage(engine_->lastError(), 4000);
            return;
        }
        refreshSnapshot();
    });
    connect(mapScene_, &TacticalMapScene::addRadarRequested, this, [this](const QPointF& c, double r) {
        if (!engine_) return;
        if (engine_->isInReplayMode()) {
            statusBar()->showMessage("Replay modunda dünya değiştirilemez. Önce canlı moda geçin.", 3000);
            return;
        }
        ZoneSnapshot z;
        z.type = ZoneType::Radar;
        z.shape = ZoneShapeType::Circle;
        z.center = c;
        z.radius = r;

        QString overlapWarn;
        const bool overlapped = hasZoneOverlapWithUav(z, overlapWarn);
        engine_->addThreat(z);
        if (!engine_->lastCommandSucceeded()) {
            statusBar()->showMessage(engine_->lastError(), 4000);
            return;
        }
        if (overlapped) {
            statusBar()->showMessage(overlapWarn, 4000);
        }
        refreshSnapshot();
    });
    connect(mapScene_, &TacticalMapScene::addNoFlyRequested, this, [this](const QPointF& c, double r) {
        if (!engine_) return;
        if (engine_->isInReplayMode()) {
            statusBar()->showMessage("Replay modunda dünya değiştirilemez. Önce canlı moda geçin.", 3000);
            return;
        }
        ZoneSnapshot z;
        z.type = ZoneType::NoFly;
        z.shape = ZoneShapeType::Circle;
        z.center = c;
        z.radius = r;

        QString overlapWarn;
        const bool overlapped = hasZoneOverlapWithUav(z, overlapWarn);
        engine_->addNoFlyZone(z);
        if (!engine_->lastCommandSucceeded()) {
            statusBar()->showMessage(engine_->lastError(), 4000);
            return;
        }
        if (overlapped) {
            statusBar()->showMessage(overlapWarn, 4000);
        }
        refreshSnapshot();
    });
    connect(mapScene_, &TacticalMapScene::addObstacleRequested, this, [this](const ObstacleSnapshot& obs) {
        if (!engine_) return;
        if (engine_->isInReplayMode()) {
            statusBar()->showMessage("Replay modunda fiziksel engel eklenemez. Önce canlı moda geçin.", 3000);
            return;
        }
        QString overlapWarn;
        const bool overlapped = hasObstacleOverlapWarning(obs, overlapWarn);
        engine_->addObstacle(obs);
        if (!engine_->lastCommandSucceeded()) {
            statusBar()->showMessage(engine_->lastError(), 4000);
            return;
        }
        if (overlapped) {
            statusBar()->showMessage(overlapWarn, 4000);
        } else {
            statusBar()->showMessage("Fiziksel engel eklendi.", 2500);
        }
        refreshSnapshot();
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
    stepErrorReported_ = false;
    lastChartReplayIndex_.reset();
    lastLiveChartTimestamp_ = -1.0;

    if (mapScene_) {
        QSignalBlocker blocker(mapScene_);
        mapScene_->cancelDrawingPreview();
        mapScene_->setInteractionMode(InteractionMode::Select);
        mapScene_->setSelectedUavId(-1);
    }
    if (mapView_) {
        mapView_->setInteractionMode(InteractionMode::Select);
    }
    if (controlPanel_) {
        controlPanel_->updateSelectedUav(nullptr, nullptr);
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

bool MainWindow::hasObstacleOverlapWarning(const ObstacleSnapshot& obs, QString& warningOut) const {
    if (!engine_) return false;
    const GuiWorldSnapshot snap = engine_->getSnapshot();
    QStringList affected;
    auto pointInside = [&](const QPointF& p) {
        if (obs.shape == ZoneShapeType::Rectangle) {
            return obs.rect.normalized().contains(p);
        }
        return QLineF(p, obs.center).length() <= obs.radius;
    };

    for (const auto& u : snap.uavs) {
        if (pointInside(u.position)) {
            affected.append(QStringLiteral("U%1").arg(u.id));
        }
    }
    if (snap.baseCommRange > 0.0 && pointInside(snap.basePosition)) {
        affected.append(QStringLiteral("Üs"));
    }
    if (affected.isEmpty()) return false;
    warningOut = QStringLiteral("Uyarı: Engel şu konumlarla çakışıyor: %1").arg(affected.join(", "));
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
        controlPanel_->updateSelectedUav(selected, hasSnap ? &activeSnap : nullptr);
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
<<<<<<< HEAD
    lastMapSize_ = QSizeF();
    resetUiStateForNewRun();
=======
>>>>>>> origin/main
    refreshSnapshot();
}

void MainWindow::onSimulationTick() {
    if (!engine_) return;

    if (engine_->isInReplayMode()) {
        if (engine_->isReplayPlaying()) {
            const bool advanced = engine_->advanceReplayByElapsed(0.05);
            if (advanced || !engine_->isReplayPlaying()) {
                refreshSnapshot();
            }
        }
        return;
    }

    if (engine_->isRunning()) {
        engine_->step(0.05);
        if (!engine_->lastCommandSucceeded() && !engine_->lastError().isEmpty()) {
            if (!stepErrorReported_) {
                stepErrorReported_ = true;
                statusBar()->showMessage(engine_->lastError(), 6000);
            }
        }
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
    const QSizeF currentSize(s.width, s.height);
    const bool mapSizeChanged = (lastMapSize_ != currentSize);
    if (mapScene_) mapScene_->renderWorld(s);
    if (mapSizeChanged && mapView_) {
        lastMapSize_ = currentSize;
        mapView_->resetViewToScene();
    }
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
<<<<<<< HEAD
        controlPanel_->updateSelectedUav(selected, &s);
        controlPanel_->updateFormationStatus(s.formationStatus, s.hasFormationStatus);
        controlPanel_->updateRelaySummary(s);
        if (!s.formationStatus.selected.isEmpty()) {
            controlPanel_->setFormationSelection(s.formationStatus.selected);
        }
=======
        controlPanel_->updateSelectedUav(selected);
>>>>>>> origin/main
    }
}

void MainWindow::syncReplayControls() {
    if (!engine_ || !replaySlider_) return;
    const std::size_t count = engine_->replayFrameCount();
<<<<<<< HEAD
    const bool hasMultiple = (count > 1);
    const bool inReplay = engine_->isInReplayMode();
    const bool playing = engine_->isReplayPlaying();

    {
        QSignalBlocker blocker(replaySlider_);
        if (!hasMultiple) {
            replaySlider_->setEnabled(false);
            replaySlider_->setRange(0, 0);
            replaySlider_->setValue(0);
        } else {
            const int lastIdx = static_cast<int>(count - 1);
            replaySlider_->setEnabled(true);
            replaySlider_->setRange(0, lastIdx);
            if (inReplay) {
                const int curIdx = std::clamp(static_cast<int>(engine_->currentReplayIndex()), 0, lastIdx);
                replaySlider_->setValue(curIdx);
            } else {
                replaySlider_->setValue(lastIdx);
            }
        }
    }

    if (replayPrevBtn_) replayPrevBtn_->setEnabled(hasMultiple && (!inReplay || engine_->currentReplayIndex() > 0));
    if (replayNextBtn_) replayNextBtn_->setEnabled(hasMultiple && (!inReplay || engine_->currentReplayIndex() + 1 < count));
    if (replayPlayPauseBtn_) {
        replayPlayPauseBtn_->setEnabled(hasMultiple);
        replayPlayPauseBtn_->setText(playing ? QStringLiteral("Replay Duraklat") : QStringLiteral("Replay Oynat"));
    }
    if (replayLiveBtn_) replayLiveBtn_->setEnabled(inReplay);

    if (replayTimeLabel_) {
        const auto firstT = (count > 0) ? engine_->replayFrameTimeSec(0) : std::nullopt;
        const auto lastT = (count > 0) ? engine_->replayFrameTimeSec(count - 1) : std::nullopt;
        if (inReplay) {
            const std::size_t idx = engine_->currentReplayIndex();
            const auto curT = engine_->replayFrameTimeSec(idx);
            replayTimeLabel_->setText(
                QStringLiteral("Replay: %1 s [%2..%3 s] (%4/%5)")
                    .arg(curT.value_or(0.0), 0, 'f', 1)
                    .arg(firstT.value_or(0.0), 0, 'f', 1)
                    .arg(lastT.value_or(0.0), 0, 'f', 1)
                    .arg(idx + 1)
                    .arg(count));
        } else {
            replayTimeLabel_->setText(
                QStringLiteral("Canlı: %1 s (%2 kare)")
                    .arg(engine_->getSnapshot().simTime, 0, 'f', 1)
                    .arg(count));
=======
    QSignalBlocker blocker(replaySlider_);
    if (count <= 1) {
        replaySlider_->setEnabled(false);
        replaySlider_->setRange(0, 0);
        replaySlider_->setValue(0);
    } else {
        const int lastIdx = static_cast<int>(count - 1);
        replaySlider_->setEnabled(true);
        replaySlider_->setRange(0, lastIdx);
        if (!engine_->isInReplayMode()) {
            replaySlider_->setValue(lastIdx);
>>>>>>> origin/main
        }
    }
}

<<<<<<< HEAD
void MainWindow::rebuildChartUpToFrame(const CoreEngineAdapter* adapter, std::size_t targetIdx) {
#ifdef AEROGRID_HAS_TELEMETRY_QT
    if (!chartDashboard_ || !adapter) return;
    const std::size_t count = adapter->replayFrameCount();
    if (count == 0) return;
    const std::size_t clamped = std::min(targetIdx, count - 1);

    const int prevSelected = (selectedUavId_ >= 0) ? selectedUavId_ : chartDashboard_->selectedUavId();
    QSignalBlocker blocker(chartDashboard_);

    applyChartReplayWindow(chartDashboard_, adapter, clamped, lastChartReplayIndex_);

    if (prevSelected >= 0) {
        chartDashboard_->selectUav(prevSelected);
    }
#else
    (void)adapter;
    (void)targetIdx;
#endif
}

=======
>>>>>>> origin/main
void MainWindow::refreshSnapshot() {
    if (!engine_) return;
    if (engine_->isInReplayMode()) {
        const auto replaySnap = engine_->currentReplaySnapshot();
        if (replaySnap.has_value()) {
            renderSnapshot(*replaySnap);
#ifdef AEROGRID_HAS_TELEMETRY_QT
            if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
                const auto frame = adapter->currentReplayFrame();
<<<<<<< HEAD
                if (frame.has_value() && telemetryModel_) {
                    auto patchedFrame = *frame;
                    aerogrid_altitude_sync::applyGuiAltitudes(patchedFrame, replaySnap->uavs, 0);
                    telemetryModel_->updateFromFrame(patchedFrame);
                }
                const std::size_t idx = adapter->currentReplayIndex();
                if (!lastChartReplayIndex_.has_value() || *lastChartReplayIndex_ != idx) {
                    rebuildChartUpToFrame(adapter, idx);
                    lastChartReplayIndex_ = idx;
=======
                if (frame.has_value()) {
                    if (telemetryModel_) telemetryModel_->updateFromFrame(*frame);
                    if (chartDashboard_) chartDashboard_->updateFromFrame(*frame);
>>>>>>> origin/main
                }
            }
#endif
            if (selectedUavId_ >= 0) {
                selectUavUnified(selectedUavId_);
            }
        }
        syncReplaySlider();
        if (controlPanel_) {
            if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
                controlPanel_->setFormationSelection(adapter->currentFormation());
            }
        }
        return;
    }

    const GuiWorldSnapshot s = engine_->getSnapshot();
    renderSnapshot(s);

#ifdef AEROGRID_HAS_TELEMETRY_QT
<<<<<<< HEAD
        if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
            if (wasInReplayMode_) {
                if (!tryChartExitReplayView(chartDashboard_)) {
                    const std::size_t count = adapter->replayFrameCount();
                    if (count > 0) {
                        lastChartReplayIndex_.reset();
                        rebuildChartUpToFrame(adapter, count - 1);
                    }
                }
                wasInReplayMode_ = false;
                lastChartReplayIndex_.reset();
            }

            const WorldSnapshot coreSnap = adapter->getCoreSnapshot();
            if (telemetryModel_) { WorldSnapshot tableSnap = coreSnap; aerogrid_altitude_sync::applyGuiAltitudes(tableSnap, s.uavs, 0); telemetryModel_->updateFromSnapshot(tableSnap); }
            if (chartDashboard_ &&
                (lastLiveChartTimestamp_ < 0.0 || coreSnap.simTimeSec > lastLiveChartTimestamp_ + 1e-9)) {
                QSignalBlocker blocker(chartDashboard_);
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
=======
    if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
        const WorldSnapshot coreSnap = adapter->getCoreSnapshot();
        if (telemetryModel_) telemetryModel_->updateFromSnapshot(coreSnap);
        if (chartDashboard_) chartDashboard_->updateFromSnapshot(coreSnap);
    }
#endif

    syncReplaySlider();
    if (controlPanel_) {
        if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
            controlPanel_->setFormationSelection(adapter->currentFormation());
>>>>>>> origin/main
        }
    }

    syncReplayControls();
}

void MainWindow::onReplaySliderChanged(int index) {
    if (!engine_ || index < 0) return;
    engine_->pauseReplay();
    if (!engine_->seekReplay(static_cast<std::size_t>(index))) return;

    const auto replaySnap = engine_->currentReplaySnapshot();
    if (!replaySnap.has_value()) return;
    renderSnapshot(*replaySnap);

#ifdef AEROGRID_HAS_TELEMETRY_QT
    if (auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_)) {
        const auto frame = adapter->currentReplayFrame();
        if (frame.has_value()) {
            if (telemetryModel_) telemetryModel_->updateFromFrame(*frame);
            if (chartDashboard_) chartDashboard_->updateFromFrame(*frame);
        }
    }
#endif
}

void MainWindow::onLoadJson() {
    QString path = QFileDialog::getOpenFileName(this, "Senaryo JSON Seç", "data/scenarios", "JSON Files (*.json)");
    if (path.isEmpty() || !engine_) return;
    QString err;
    if (!engine_->loadScenario(path, err)) {
        QMessageBox::warning(this, "Senaryo Hatası", err);
    } else {
<<<<<<< HEAD
        resetUiStateForNewRun();
=======
#ifdef AEROGRID_HAS_TELEMETRY_QT
        if (chartDashboard_) chartDashboard_->clear();
#endif
>>>>>>> origin/main
        refreshSnapshot();
        statusBar()->showMessage("Senaryo yüklendi: " + path, 3000);
    }
}
void MainWindow::onAddUav() {
    if (!engine_) return;
    if (engine_->isInReplayMode()) {
        statusBar()->showMessage("Replay modunda yeni İHA eklenemez.", 3000);
        return;
    }
    auto* adapter = dynamic_cast<CoreEngineAdapter*>(engine_);
    if (!adapter) {
        statusBar()->showMessage("Bu motor uçuş öncesi İHA eklemeyi desteklemiyor.", 3000);
        return;
    }
    // Uçuş başladıysa dünyayı sessizce sıfırlamadan reddet (G5)
    const WorldSnapshot snap = adapter->getCoreSnapshot();
    if (engine_->isRunning() || snap.simTimeSec > 1e-9) {
        QMessageBox::information(
            this,
            "Uçuş Öncesi Düzenleyici",
            "Uçuş başlamışken yeni İHA eklenemez ve mevcut dünya sıfırlanmaz. "
            "Araç eklemek için önce RESET ile başlangıca dönün.");
        return;
    }

    AddUavDialog dlg(adapter->activeScenario(), this);
    if (dlg.exec() != QDialog::Accepted) {
        return; // İptalde hiçbir değişiklik yapılmaz
    }

    Scenario updated = adapter->activeScenario();
    updated.uavs.push_back(dlg.resultSpec());

    QString err;
    if (!adapter->applyScenario(updated, err)) {
        QMessageBox::warning(this, "İHA Eklenemedi", err);
        return;
    }

    resetUiStateForNewRun();
    refreshSnapshot();
    statusBar()->showMessage(
        QStringLiteral("Yeni İHA eklendi: U%1").arg(dlg.resultSpec().id), 3000);
}