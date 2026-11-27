#include "gui/MainWindow.h"

#include <QFile>
#include <QGraphicsEllipseItem>
#include <QGraphicsTextItem>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMessageBox>
#include <QAction>
#include <QActionGroup>
#include <QComboBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QFrame>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QHeaderView>
#include <QLabel>
#include <QPainter>
#include <QPen>
#include <QPushButton>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QToolBar>
#include <QVBoxLayout>
#include <QWidget>
#include <QGraphicsLineItem>
#include <QGraphicsRectItem>

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent) {
    setWindowTitle("AeroGrid - UAV Swarm Tactical Control");
    resize(1280, 800);

    applyDarkTheme();
    setupToolBar();
    setupCentralMap();
    setupRightPanel();
    setupBottomPanel();

    statusBar()->showMessage("Hazir | Mod: Select | 800x600 Taktik Harita");
}

void MainWindow::applyDarkTheme() {
    setStyleSheet(R"(
        QMainWindow, QWidget {
            background-color: #12161f;
            color: #e2e8f0;
            font-family: "Segoe UI", Arial, sans-serif;
            font-size: 13px;
        }
        QToolBar {
            background-color: #1a202c;
            border-bottom: 1px solid #2d3748;
            spacing: 6px;
            padding: 4px;
        }
        QToolButton {
            background-color: #252f3f;
            color: #e2e8f0;
            border: 1px solid #374151;
            border-radius: 4px;
            padding: 5px 10px;
        }
        QToolButton:hover {
            background-color: #374151;
        }
        QToolButton:checked {
            background-color: #2563eb;
            border-color: #3b82f6;
            color: #ffffff;
        }
        QDockWidget {
            titlebar-close-icon: none;
            font-weight: bold;
        }
        QDockWidget::title {
            background-color: #1a202c;
            padding: 6px;
            border-bottom: 1px solid #2d3748;
        }
        QComboBox, QPushButton {
            background-color: #252f3f;
            border: 1px solid #374151;
            border-radius: 4px;
            padding: 5px 8px;
        }
        QPushButton:hover {
            background-color: #374151;
        }
        QTableWidget {
            background-color: #0f131a;
            gridline-color: #2d3748;
            border: none;
        }
        QHeaderView::section {
            background-color: #1a202c;
            color: #94a3b8;
            padding: 4px;
            border: 1px solid #2d3748;
        }
        QStatusBar {
            background-color: #1a202c;
            border-top: 1px solid #2d3748;
            color: #94a3b8;
        }
    )");
}

void MainWindow::setupToolBar() {
    auto* toolbar = addToolBar("Main Controls");
    toolbar->setMovable(false);

    // Senaryo ve simulasyon kontrolleri
    auto* loadAction = toolbar->addAction("Load JSON");
    auto* startAction = toolbar->addAction("START");
    auto* pauseAction = toolbar->addAction("PAUSE");
    auto* resetAction = toolbar->addAction("RESET");

    connect(loadAction, &QAction::triggered, this, &MainWindow::onLoadJson);
    connect(startAction, &QAction::triggered, this, &MainWindow::onStart);
    connect(pauseAction, &QAction::triggered, this, &MainWindow::onPause);
    connect(resetAction, &QAction::triggered, this, &MainWindow::onReset);

    toolbar->addSeparator();

    // Etkilesim modlari (ayni anda sadece biri aktif olur)
    m_modeGroup = new QActionGroup(this);
    m_modeGroup->setExclusive(true);

    auto* selectMode = toolbar->addAction("Select");
    auto* waypointMode = toolbar->addAction("Set Waypoint");
    auto* radarMode = toolbar->addAction("Add Radar");
    auto* noFlyMode = toolbar->addAction("Add No-Fly");
    auto* panMode = toolbar->addAction("Pan");

    for (QAction* act : {selectMode, waypointMode, radarMode, noFlyMode, panMode}) {
        act->setCheckable(true);
        m_modeGroup->addAction(act);
    }
    selectMode->setChecked(true);

    connect(m_modeGroup, &QActionGroup::triggered,
            this, &MainWindow::onInteractionModeChanged);
}

void MainWindow::setupCentralMap() {
    constexpr int mapWidth = 800;
    constexpr int mapHeight = 600;

    m_scene = new QGraphicsScene(0, 0, mapWidth, mapHeight, this);
    m_scene->setBackgroundBrush(QColor("#0b0f17"));
    drawBackgroundGrid(mapWidth, mapHeight, 50);

    m_view = new QGraphicsView(m_scene, this);
    m_view->setRenderHint(QPainter::Antialiasing, true);
    m_view->setViewportUpdateMode(QGraphicsView::FullViewportUpdate);
    m_view->setDragMode(QGraphicsView::NoDrag);

    setCentralWidget(m_view);
}

void MainWindow::drawBackgroundGrid(int width, int height, int step) {
    QPen gridPen(QColor("#1e293b"), 1);
    QPen borderPen(QColor("#3b82f6"), 2);

    for (int x = 0; x <= width; x += step) {
        auto* line = m_scene->addLine(x, 0, x, height, gridPen);
        line->setZValue(0);
    }
    for (int y = 0; y <= height; y += step) {
        auto* line = m_scene->addLine(0, y, width, y, gridPen);
        line->setZValue(0);
    }

    auto* border = m_scene->addRect(0, 0, width, height, borderPen);
    border->setZValue(0);
}

void MainWindow::setupRightPanel() {
    auto* rightDock = new QDockWidget("Radar HUD & Control Panel", this);
    rightDock->setAllowedAreas(Qt::RightDockWidgetArea | Qt::LeftDockWidgetArea);
    rightDock->setFeatures(QDockWidget::DockWidgetMovable);

    auto* container = new QWidget(rightDock);
    auto* layout = new QVBoxLayout(container);

    // Radar HUD alani (Hafta 6'da RadarSweepWidget buraya gelecek)
    auto* radarPlaceholder = new QLabel("RADAR HUD\n(RadarSweepWidget Alani)", container);
    radarPlaceholder->setAlignment(Qt::AlignCenter);
    radarPlaceholder->setMinimumSize(220, 220);
    radarPlaceholder->setStyleSheet(
        "background-color: #07130d; color: #22c55e; "
        "border: 1px solid #166534; border-radius: 6px; font-weight: bold;");
    layout->addWidget(radarPlaceholder);

    // Formasyon secimi
    layout->addWidget(new QLabel("Swarm Formation:", container));
    m_formationCombo = new QComboBox(container);
    m_formationCombo->addItems({"Line", "V-Formation", "Circle", "Grid"});
    connect(m_formationCombo, &QComboBox::currentTextChanged,
            this, &MainWindow::onFormationChanged);
    layout->addWidget(m_formationCombo);

    // Secili UAV bilgi karti
    auto* divider = new QFrame(container);
    divider->setFrameShape(QFrame::HLine);
    layout->addWidget(divider);

    layout->addWidget(new QLabel("Selected UAV:", container));
    m_selectedUavLabel = new QLabel(
        "ID: -\nType: -\nMode: -\nBattery: -\nComm: -", container);
    m_selectedUavLabel->setStyleSheet(
        "background-color: #1a202c; padding: 8px; border-radius: 4px;");
    layout->addWidget(m_selectedUavLabel);

    layout->addStretch();
    rightDock->setWidget(container);
    addDockWidget(Qt::RightDockWidgetArea, rightDock);
}

void MainWindow::setupBottomPanel() {
    auto* bottomDock = new QDockWidget("Telemetry & Replay (Member 4 Integration)", this);
    bottomDock->setAllowedAreas(Qt::BottomDockWidgetArea);
    bottomDock->setFeatures(QDockWidget::DockWidgetMovable);

    auto* tabs = new QTabWidget(bottomDock);

    // Gecici Telemetri Tablosu (Uye 4 TelemetryTableModel gelince degisecek)
   m_telemetryTable = new QTableWidget(0, 6, tabs);
    m_telemetryTable->setHorizontalHeaderLabels({"ID", "Type", "Position (X, Y)", "Battery %", "Mode", "Comm"});
    m_telemetryTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    tabs->addTab(m_telemetryTable, "UAV Telemetry Table");

    // Gecici Grafikler / Replay alani
    auto* chartsPlaceholder = new QLabel("Live Charts & Replay Controls (Member 4 Widgets)", tabs);
    chartsPlaceholder->setAlignment(Qt::AlignCenter);
    tabs->addTab(chartsPlaceholder, "Live Charts / Replay");

    bottomDock->setWidget(tabs);
    bottomDock->setMinimumHeight(180);
    addDockWidget(Qt::BottomDockWidgetArea, bottomDock);
}

void MainWindow::onLoadJson() {
    const QString path = QFileDialog::getOpenFileName(
        this, "Senaryo JSON Dosyasi Sec", "", "JSON Files (*.json)");
    if (!path.isEmpty()) {
        loadMockScenario(path);
    }
}

void MainWindow::loadMockScenario(const QString& filePath) {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        QMessageBox::warning(this, "Hata", "JSON dosyasi acilamadi!");
        return;
    }

    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll());
    if (!doc.isObject()) {
        QMessageBox::warning(this, "Hata", "Gecersiz JSON formati!");
        return;
    }

    const QJsonObject root = doc.object();

    // 1. Harita boyutunu al ve sahneyi temizle
    const QJsonObject mapObj = root["map"].toObject();
    const int mapW = mapObj["width"].toInt(800);
    const int mapH = mapObj["height"].toInt(600);

    m_scene->clear();
    m_scene->setSceneRect(0, 0, mapW, mapH);
    drawBackgroundGrid(mapW, mapH, 50);

    // 2. Engelleri ciz (Z = 10)
    for (const QJsonValue& val : root["obstacles"].toArray()) {
        const QJsonObject obs = val.toObject();
        auto* rect = m_scene->addRect(
            obs["x"].toDouble(), obs["y"].toDouble(),
            obs["width"].toDouble(), obs["height"].toDouble(),
            QPen(QColor("#94a3b8"), 1), QBrush(QColor(100, 116, 139, 180)));
        rect->setZValue(10);
    }

    // 3. Yasak bolgeleri ciz (Z = 20)
    for (const QJsonValue& val : root["noFlyZones"].toArray()) {
        const QJsonObject nfz = val.toObject();
        const QJsonObject center = nfz["center"].toObject();
        const double r = nfz["radius"].toDouble();
        auto* circle = m_scene->addEllipse(
            center["x"].toDouble() - r, center["y"].toDouble() - r, r * 2, r * 2,
            QPen(QColor("#ef4444"), 2, Qt::DashLine), QBrush(QColor(239, 68, 68, 60)));
        circle->setZValue(20);
    }

    // 4. Radar tehditlerini ciz (Z = 30)
    for (const QJsonValue& val : root["threatZones"].toArray()) {
        const QJsonObject tz = val.toObject();
        const QJsonObject center = tz["center"].toObject();
        const double r = tz["radius"].toDouble();
        auto* radar = m_scene->addEllipse(
            center["x"].toDouble() - r, center["y"].toDouble() - r, r * 2, r * 2,
            QPen(QColor("#f59e0b"), 2), QBrush(QColor(245, 158, 11, 50)));
        radar->setZValue(30);
    }

    // 5. IHA'lari ciz (Z = 50) ve tabloyu doldur
    const QJsonArray uavs = root["uavs"].toArray();
    m_telemetryTable->setRowCount(uavs.size());

    for (int i = 0; i < uavs.size(); ++i) {
        const QJsonObject u = uavs[i].toObject();
        const QString id = u["id"].toString();
        const QString type = u["type"].toString();
        const QJsonObject pos = u["position"].toObject();
        const double x = pos["x"].toDouble();
        const double y = pos["y"].toDouble();
        const double battery = u["battery"].toDouble();

        // Tipine gore renk sec
        QColor color = QColor("#38bdf8"); // Recon (Mavi)
        if (type == "Cargo") color = QColor("#fbbf24"); // Cargo (Sari)
        else if (type == "Relay") color = QColor("#4ade80"); // Relay (Yesil)

        auto* dot = m_scene->addEllipse(x - 7, y - 7, 14, 14, QPen(Qt::white, 1), QBrush(color));
        dot->setZValue(50);

        auto* label = m_scene->addText(id);
        label->setDefaultTextColor(Qt::white);
        label->setPos(x + 8, y - 10);
        label->setZValue(51);

        // Tablo satirini doldur
        m_telemetryTable->setItem(i, 0, new QTableWidgetItem(id));
        m_telemetryTable->setItem(i, 1, new QTableWidgetItem(type));
        m_telemetryTable->setItem(i, 2, new QTableWidgetItem(QString("%1, %2").arg(x).arg(y)));
        m_telemetryTable->setItem(i, 3, new QTableWidgetItem(QString("%1%").arg(battery)));
        m_telemetryTable->setItem(i, 4, new QTableWidgetItem("Idle"));
        m_telemetryTable->setItem(i, 5, new QTableWidgetItem("Connected"));
    }

    statusBar()->showMessage(QString("Senaryo yuklendi: %1 (%2 IHA)").arg(root["scenarioName"].toString()).arg(uavs.size()));
}

void MainWindow::onStart() {
    statusBar()->showMessage("Simulasyon baslatildi (Mock)");
}

void MainWindow::onPause() {
    statusBar()->showMessage("Simulasyon duraklatildi (Mock)");
}

void MainWindow::onReset() {
    statusBar()->showMessage("Simulasyon sifirlandi (Mock)");
}

void MainWindow::onFormationChanged(const QString& formation) {
    statusBar()->showMessage("Formasyon degistirildi: " + formation);
}

void MainWindow::onInteractionModeChanged(QAction* action) {
    if (!action) return;

    if (action->text() == "Pan") {
        m_view->setDragMode(QGraphicsView::ScrollHandDrag);
    } else {
        m_view->setDragMode(QGraphicsView::NoDrag);
    }
    statusBar()->showMessage("Aktif Etkilesim Modu: " + action->text());
}