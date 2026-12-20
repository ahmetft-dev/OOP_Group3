#include "MainWindow.h"

#include "AddVehicleDialog.h"
#include "ElectricCar.h"
#include "LotCanvas.h"
#include "Theme.h"

#include <QFontMetrics>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QStatusBar>
#include <QTime>
#include <QVBoxLayout>
#include <QVariant>
#include <QWidget>

namespace {
QLabel* text(const QString& value, const QString& role, QWidget* parent) {
    auto* label = new QLabel(value, parent);
    label->setObjectName(role);
    return label;
}

QFrame* separator(QWidget* parent) {
    auto* line = new QFrame(parent);
    line->setObjectName("separator");
    line->setFixedHeight(1);
    return line;
}

QWidget* makeMetricWidget(const QString& label, QLabel*& number, QWidget* parent) {
    auto* container = new QWidget(parent);
    auto* layout = new QVBoxLayout(container);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(4);
    layout->addWidget(text(label, "metricLabel", container));
    number = text("00", "metricNumber", container);
    layout->addWidget(number);
    return container;
}
}

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle(QStringLiteral("PARK / 01    \u2014    Parking operations"));
    resize(1460, 890);
    setMinimumSize(1100, 710);
    buildUi();
    refreshUi();
}

QString MainWindow::spotTypeLabel(SpotType type) {
    switch (type) {
        case SpotType::Car: return "STANDARD / CAR";
        case SpotType::Motorcycle: return "TWO-WHEEL / MOTORCYCLE";
        case SpotType::Electric: return "EV / CHARGING BAY";
    }
    return "UNKNOWN";
}

QString MainWindow::vehicleTypeLabel(const Vehicle* vehicle) {
    if (!vehicle) return "UNKNOWN";
    if (dynamic_cast<const ElectricCar*>(vehicle)) return "ELECTRIC";
    return QString::fromStdString(vehicle->getType()).toUpper();
}

QString MainWindow::selectedVehiclePlate() const {
    return vehicleList_ && vehicleList_->currentItem()
        ? vehicleList_->currentItem()->data(Qt::UserRole).toString()
        : QString();
}

const Vehicle* MainWindow::findRegisteredVehicle(const QString& plate) const {
    if (plate.isEmpty()) return nullptr;
    for (const auto& vehicle : controller_.vehicles()) {
        if (QString::fromStdString(vehicle->getPlate()) == plate) {
            return vehicle.get();
        }
    }
    return nullptr;
}

void MainWindow::buildUi() {
    setStyleSheet(ParkTheme::windowStyle());

    auto* shell = new QWidget(this);
    shell->setObjectName("shell");
    auto* shellLayout = new QHBoxLayout(shell);
    shellLayout->setContentsMargins(0, 0, 0, 0);
    shellLayout->setSpacing(0);
    setCentralWidget(shell);

    // Identity rail, intentionally free of nonfunctional navigation buttons.
    auto* rail = new QWidget(shell);
    rail->setObjectName("rail");
    rail->setFixedWidth(78);
    auto* railLayout = new QVBoxLayout(rail);
    railLayout->setContentsMargins(0, 24, 0, 25);
    railLayout->setSpacing(3);
    auto* brand = text("P/", "brand", rail);
    brand->setAlignment(Qt::AlignHCenter);
    railLayout->addWidget(brand);
    railLayout->addSpacing(38);
    auto* locationTag = text("LOT", "railText", rail);
    locationTag->setAlignment(Qt::AlignHCenter);
    railLayout->addWidget(locationTag);
    auto* level = text("01", "railNumber", rail);
    level->setAlignment(Qt::AlignHCenter);
    railLayout->addWidget(level);
    railLayout->addStretch();
    auto* footer = text("CENG\n201", "railText", rail);
    footer->setAlignment(Qt::AlignHCenter);
    railLayout->addWidget(footer);
    shellLayout->addWidget(rail);

    auto* content = new QWidget(shell);
    content->setObjectName("workArea");
    auto* contentLayout = new QVBoxLayout(content);
    contentLayout->setContentsMargins(0, 0, 0, 0);
    contentLayout->setSpacing(0);
    shellLayout->addWidget(content, 1);

    auto* topbar = new QWidget(content);
    topbar->setObjectName("topbar");
    topbar->setFixedHeight(108);
    auto* topLayout = new QHBoxLayout(topbar);
    topLayout->setContentsMargins(34, 17, 32, 18);
    topLayout->setSpacing(34);
    auto* titles = new QVBoxLayout;
    titles->setSpacing(6);
    titles->addWidget(text("PARKING / OPERATIONS", "pageTitle", topbar));
    titles->addWidget(text("LIVE FLOOR PLAN     /     VEHICLE REGISTRY     /     CHARGING CONTROL", "pageSubtitle", topbar));
    topLayout->addLayout(titles, 1);

    auto* measures = new QHBoxLayout;
    measures->setSpacing(28);
    auto* fixedMetric = new QLabel("12", topbar);
    fixedMetric->setObjectName("metricNumber");
    auto* mFixed = new QVBoxLayout;
    mFixed->setSpacing(4);
    mFixed->addWidget(text("TOTAL BAYS", "metricLabel", topbar));
    mFixed->addWidget(fixedMetric);
    measures->addLayout(mFixed);
    measures->addWidget(makeMetricWidget("OCCUPIED", occupancyMetric_, topbar));
    measures->addWidget(makeMetricWidget("CHARGING", activeMetric_, topbar));
    topLayout->addLayout(measures);
    contentLayout->addWidget(topbar);

    auto* stage = new QWidget(content);
    stage->setObjectName("workArea");
    auto* stageLayout = new QHBoxLayout(stage);
    stageLayout->setContentsMargins(0, 0, 0, 0);
    stageLayout->setSpacing(0);
    contentLayout->addWidget(stage, 1);

    auto* mapColumn = new QWidget(stage);
    mapColumn->setObjectName("workArea");
    auto* mapLayout = new QVBoxLayout(mapColumn);
    mapLayout->setContentsMargins(31, 26, 31, 20);
    mapLayout->setSpacing(10);
    auto* mapHead = new QHBoxLayout;
    mapHead->addWidget(text("FLOOR 01   /   PARKING PLAN", "caption", mapColumn));
    mapHead->addStretch();
    mapHead->addWidget(text("SELECT A BAY TO MANAGE IT", "smallNote", mapColumn));
    mapLayout->addLayout(mapHead);
    canvas_ = new LotCanvas(mapColumn);
    connect(canvas_, &LotCanvas::spotSelected, this, [this](int id) { selectSpot(id); });
    mapLayout->addWidget(canvas_, 1);
    auto* mapFoot = new QHBoxLayout;
    mapFoot->addWidget(text("INTERACTIVE / Click a bay or use arrow keys when the plan has focus.", "smallNote", mapColumn));
    mapFoot->addStretch();
    mapLayout->addLayout(mapFoot);
    stageLayout->addWidget(mapColumn, 1);

    // A narrow, typographic inspector instead of a stack of similarly sized cards.
    auto* inspectorScroll = new QScrollArea(stage);
    inspectorScroll->setFixedWidth(404);
    inspectorScroll->setWidgetResizable(true);
    inspectorScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    inspectorScroll->setObjectName("inspector");
    auto* inspector = new QWidget(inspectorScroll);
    inspector->setObjectName("inspectorSurface");
    auto* side = new QVBoxLayout(inspector);
    side->setContentsMargins(27, 25, 27, 25);
    side->setSpacing(12);

    side->addWidget(text("01    /    BAY INSPECTOR", "caption", inspector));
    selectedNumber_ = text("01", "bayNumber", inspector);
    selectedNumber_->setFixedHeight(85);
    side->addWidget(selectedNumber_);
    selectedType_ = text("STANDARD / CAR", "bayType", inspector);
    side->addWidget(selectedType_);
    selectedState_ = text("AVAILABLE", "bayState", inspector);
    side->addWidget(selectedState_);
    selectedPlate_ = text(QStringLiteral("\u2014"), "bayPlate", inspector);
    selectedPlate_->setFixedHeight(34);
    side->addWidget(selectedPlate_);

    side->addSpacing(5);
    side->addWidget(separator(inspector));
    side->addSpacing(8);

    auto* registryHeader = new QHBoxLayout;
    registryHeader->setSpacing(4);
    registryHeader->addWidget(text("VEHICLE REGISTRY", "caption", inspector));
    registryHeader->addStretch();
    registeredMetric_ = text("00", "caption", inspector);
    registryHeader->addWidget(registeredMetric_);
    side->addLayout(registryHeader);

    auto* registerButton = new QPushButton("+   REGISTER VEHICLE", inspector);
    registerButton->setObjectName("quiet");
    registerButton->setCursor(Qt::PointingHandCursor);
    connect(registerButton, &QPushButton::clicked, this, [this]() { addVehicle(); });
    side->addWidget(registerButton, 0, Qt::AlignLeft);

    vehicleList_ = new QListWidget(inspector);
    vehicleList_->setSelectionMode(QAbstractItemView::SingleSelection);
    vehicleList_->setMinimumHeight(154);
    vehicleList_->setMaximumHeight(240);
    vehicleList_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    vehicleList_->setAccessibleName("Registered vehicles");
    connect(vehicleList_, &QListWidget::itemSelectionChanged, this, [this]() { onVehicleSelectionChanged(); });
    side->addWidget(vehicleList_);
    registryEmpty_ = text("No vehicles registered yet.", "emptyRegistry", inspector);
    side->addWidget(registryEmpty_);

    selectedVehicleStatus_ = text("Selected vehicle: None", "smallNote", inspector);
    selectedVehicleStatus_->setWordWrap(true);
    side->addWidget(selectedVehicleStatus_);
    side->addSpacing(2);

    parkButton_ = new QPushButton("PARK SELECTED VEHICLE", inspector);
    parkButton_->setObjectName("primary");
    connect(parkButton_, &QPushButton::clicked, this, [this]() { parkSelected(); });
    side->addWidget(parkButton_);

    releaseButton_ = new QPushButton("RELEASE FROM BAY", inspector);
    connect(releaseButton_, &QPushButton::clicked, this, [this]() { removeSelected(); });
    side->addWidget(releaseButton_);

    actionHint_ = text("Select a vehicle and an available matching bay.", "actionHint", inspector);
    actionHint_->setWordWrap(true);
    side->addWidget(actionHint_);

    side->addSpacing(6);
    side->addWidget(separator(inspector));
    side->addSpacing(8);
    side->addWidget(text("ELECTRIC CHARGING", "caption", inspector));

    auto* chargeRow = new QHBoxLayout;
    chargeRow->setSpacing(8);
    startChargeButton_ = new QPushButton("START CHARGING", inspector);
    startChargeButton_->setObjectName("charging");
    stopChargeButton_ = new QPushButton("STOP CHARGING", inspector);
    startChargeButton_->setAccessibleName("Start electric vehicle charging");
    stopChargeButton_->setAccessibleName("Stop electric vehicle charging");
    chargeRow->addWidget(startChargeButton_);
    chargeRow->addWidget(stopChargeButton_);
    connect(startChargeButton_, &QPushButton::clicked, this, [this]() { startChargingSelected(); });
    connect(stopChargeButton_, &QPushButton::clicked, this, [this]() { stopChargingSelected(); });
    side->addLayout(chargeRow);

    side->addSpacing(9);
    side->addWidget(separator(inspector));
    side->addSpacing(7);
    side->addWidget(text("ACTIVITY", "caption", inspector));
    activityMessage_ = text("System ready. Register a vehicle to begin.", "activityMessage", inspector);
    activityMessage_->setWordWrap(true);
    activityMessage_->setMinimumHeight(43);
    side->addWidget(activityMessage_);
    side->addStretch();

    inspectorScroll->setWidget(inspector);
    stageLayout->addWidget(inspectorScroll);

    statusBar()->showMessage(
        QStringLiteral("PARK / 01    \u2022    Parking rules are enforced by the supplied C++ model."));
}

void MainWindow::selectSpot(int id) {
    const ParkingSpot* spot = controller_.lot().getSpot(id);
    if (!spot) return;
    selectedSpot_ = id;

    QString syncedPlate;
    if (spot->isOccupied() && spot->getVehicle()) {
        const Vehicle* current = findRegisteredVehicle(selectedVehiclePlate());
        const bool keepingUnparkedSelection = current && controller_.parkedSpotId(current) < 0;
        if (!keepingUnparkedSelection) {
            syncedPlate = QString::fromStdString(spot->getVehicle()->getPlate());
        }
    }
    refreshUi(syncedPlate);
}

void MainWindow::onVehicleSelectionChanged() {
    if (const Vehicle* vehicle = findRegisteredVehicle(selectedVehiclePlate())) {
        const int parkedAt = controller_.parkedSpotId(vehicle);
        if (parkedAt > 0 && parkedAt != selectedSpot_) {
            selectedSpot_ = parkedAt;
            canvas_->setSelectedSpot(selectedSpot_);
        }
    }
    refreshSelection();
}

void MainWindow::refreshUi(const QString& preferredPlate) {
    const auto& spots = controller_.lot().getSpots();
    QVector<LotCanvas::Bay> bays;
    int occupied = 0;
    int charging = 0;

    for (const ParkingSpot& spot : spots) {
        const auto* ev = dynamic_cast<const ElectricCar*>(spot.getVehicle());
        const bool active = ev && ev->isCharging();
        bays.push_back({spot.getId(), spot.getType(),
                        spot.isOccupied() ? QString::fromStdString(spot.getVehicle()->getPlate()) : QString(),
                        spot.isOccupied(), active});
        if (spot.isOccupied()) ++occupied;
        if (active) ++charging;
    }
    canvas_->setBays(bays);
    canvas_->setSelectedSpot(selectedSpot_);
    occupancyMetric_->setText(QString("%1").arg(occupied, 2, 10, QChar('0')));
    activeMetric_->setText(QString("%1").arg(charging, 2, 10, QChar('0')));
    registeredMetric_->setText(QString("%1 REGISTERED").arg(static_cast<int>(controller_.vehicles().size())));

    const QString targetPlate = preferredPlate.isEmpty() ? selectedVehiclePlate() : preferredPlate;
    {
        QSignalBlocker blocker(vehicleList_);
        vehicleList_->clear();
        for (const auto& v : controller_.vehicles()) {
            const QString plate = QString::fromStdString(v->getPlate());
            const int parkedAt = controller_.parkedSpotId(v.get());
            const auto* ev = dynamic_cast<const ElectricCar*>(v.get());
            const bool isCharging = parkedAt > 0 && ev && ev->isCharging();
            const QString location = isCharging
                ? QString("CHARGING  /  BAY %1").arg(parkedAt, 2, 10, QChar('0'))
                : (parkedAt > 0
                    ? QString("PARKED  /  BAY %1").arg(parkedAt, 2, 10, QChar('0'))
                    : QStringLiteral("NOT PARKED"));

            auto* item = new QListWidgetItem(vehicleList_);
            item->setData(Qt::UserRole, plate);
            item->setSizeHint(QSize(318, 61));

            auto* row = new QWidget(vehicleList_);
            row->setAttribute(Qt::WA_TranslucentBackground);
            row->setAttribute(Qt::WA_TransparentForMouseEvents, true);
            auto* rowLayout = new QVBoxLayout(row);
            rowLayout->setContentsMargins(9, 7, 9, 7);
            rowLayout->setSpacing(3);

            auto* rowTop = new QHBoxLayout;
            rowTop->setSpacing(9);
            auto* plateLabel = text(plate, "registryPlate", row);
            plateLabel->setText(plateLabel->fontMetrics().elidedText(plate, Qt::ElideMiddle, 160));
            plateLabel->setToolTip(plate);
            plateLabel->setMinimumWidth(0);
            rowTop->addWidget(plateLabel, 1);
            auto* typeLabel = text(vehicleTypeLabel(v.get()), "registryType", row);
            typeLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            rowTop->addWidget(typeLabel);
            rowLayout->addLayout(rowTop);

            auto* locationLabel = text(location, "registryLocation", row);
            if (isCharging) {
                locationLabel->setStyleSheet("color: #A63E1B; font-weight: 600;");
            }
            rowLayout->addWidget(locationLabel);
            vehicleList_->setItemWidget(item, row);

            if (!targetPlate.isEmpty() && plate == targetPlate) {
                vehicleList_->setCurrentItem(item);
                vehicleList_->scrollToItem(item);
            }
        }
    }
    registryEmpty_->setVisible(controller_.vehicles().empty());
    refreshSelection();
}

void MainWindow::refreshSelection() {
    const ParkingSpot* selected = controller_.lot().getSpot(selectedSpot_);
    selectedNumber_->setText(QString("%1").arg(selectedSpot_, 2, 10, QChar('0')));
    selectedType_->setText(selected ? spotTypeLabel(selected->getType()) : "SELECT A BAY");

    if (selected && selected->isOccupied() && selected->getVehicle()) {
        selectedPlate_->setText(
            QString("%1  \u2022  %2")
                .arg(QString::fromStdString(selected->getVehicle()->getPlate()),
                     vehicleTypeLabel(selected->getVehicle())));
    } else {
        selectedPlate_->setText(QStringLiteral("\u2014"));
    }

    const auto* electric = selected ? dynamic_cast<const ElectricCar*>(selected->getVehicle()) : nullptr;
    const bool active = electric && electric->isCharging();
    selectedState_->setText(active ? "CHARGING" :
                            (selected && selected->isOccupied() ? "OCCUPIED" : "AVAILABLE"));
    selectedState_->setStyleSheet(active
        ? "color: #A63E1B;"
        : (selected && selected->isOccupied() ? "color: #45586C;" : "color: #1E6B52;"));

    const Vehicle* chosenVehicle = findRegisteredVehicle(selectedVehiclePlate());
    const int chosenSpot = chosenVehicle ? controller_.parkedSpotId(chosenVehicle) : -1;
    const bool alreadyParked = chosenSpot > 0;
    const bool chosenInSelectedBay = chosenVehicle && chosenSpot == selectedSpot_;

    if (!chosenVehicle) {
        selectedVehicleStatus_->setText("Selected vehicle: None");
    } else {
        const QString vPlate = QString::fromStdString(chosenVehicle->getPlate());
        const QString vType = vehicleTypeLabel(chosenVehicle);
        const auto* chosenEv = dynamic_cast<const ElectricCar*>(chosenVehicle);
        const bool chosenCharging = alreadyParked && chosenEv && chosenEv->isCharging();
        const QString stateText = chosenCharging
            ? QString("CHARGING AT BAY %1").arg(chosenSpot, 2, 10, QChar('0'))
            : (alreadyParked
                ? QString("PARKED AT BAY %1").arg(chosenSpot, 2, 10, QChar('0'))
                : QStringLiteral("NOT PARKED"));
        selectedVehicleStatus_->setText(
            QString("Selected vehicle: %1 (%2)  \u2014  %3").arg(vPlate, vType, stateText));
    }

    // Query the supplied model instead of copying parking compatibility rules into the GUI.
    const bool canPark = chosenVehicle && selected && !alreadyParked && selected->canPark(chosenVehicle);
    parkButton_->setEnabled(canPark);
    releaseButton_->setEnabled(selected && selected->isOccupied());
    startChargeButton_->setEnabled(selected && selected->getType() == SpotType::Electric && electric && !active);
    stopChargeButton_->setEnabled(active);

    if (active) {
        actionHint_->setText(
            QString("Bay %1 is actively charging. Stop charging or release the vehicle.")
                .arg(selectedSpot_, 2, 10, QChar('0')));
    } else if (chosenInSelectedBay) {
        if (selected && selected->getType() == SpotType::Electric && electric) {
            actionHint_->setText("Electric vehicle parked in charging bay. Start charging or release it.");
        } else {
            actionHint_->setText("Selected vehicle is parked in this bay. You can release it from here.");
        }
    } else if (!chosenVehicle) {
        if (selected && selected->isOccupied()) {
            actionHint_->setText(selected->getType() == SpotType::Electric && electric
                ? "Occupied electric bay. You can start charging or release the vehicle."
                : "This bay is occupied. Release the vehicle or select another bay.");
        } else {
            actionHint_->setText("Select a vehicle from the registry to park it in this bay.");
        }
    } else if (alreadyParked) {
        actionHint_->setText(
            QString("This vehicle is already parked at Bay %1. Select Bay %1 to release or manage it.")
                .arg(chosenSpot, 2, 10, QChar('0')));
    } else if (selected && selected->isOccupied()) {
        actionHint_->setText(
            QString("Bay %1 is occupied. Release its vehicle first or choose an available bay.")
                .arg(selectedSpot_, 2, 10, QChar('0')));
    } else if (!canPark) {
        actionHint_->setText("Incompatible bay. Select a space that accepts this vehicle type.");
    } else {
        actionHint_->setText(
            QString("Ready to park %1 in Bay %2.")
                .arg(selectedVehiclePlate(), QString("%1").arg(selectedSpot_, 2, 10, QChar('0'))));
    }
}

void MainWindow::displayResult(const ParkingController::Result& result, const QString& preferredPlate) {
    const QString timestamp = QTime::currentTime().toString("HH:mm:ss");
    const QString msg = QString::fromStdString(result.message);
    const QString prefix = result.success ? QStringLiteral("OK") : QStringLiteral("ERROR");

    activityMessage_->setText(QString("[%1] %2  \u2014  %3").arg(timestamp, prefix, msg));
    activityMessage_->setStyleSheet(result.success
        ? "color: #1E6B52; font-weight: 600;"
        : "color: #A63E1B; font-weight: 600;");
    statusBar()->showMessage(
        QString("%1  \u2022  %2").arg(prefix, msg),
        result.success ? 5000 : 7000);

    refreshUi(preferredPlate);

    if (!result.success) {
        QMessageBox warning(this);
        warning.setWindowTitle("Parking restriction");
        warning.setIcon(QMessageBox::Warning);
        warning.setText(msg);
        warning.setStandardButtons(QMessageBox::Ok);
        warning.setStyleSheet(ParkTheme::messageStyle());
        warning.setAttribute(Qt::WA_StyledBackground, true);
        warning.exec();
    }
}

void MainWindow::addVehicle() {
    AddVehicleDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) return;
    const auto result = controller_.addVehicle(dialog.plate(), dialog.kind());
    const QString newPlate = result.success && !controller_.vehicles().empty()
        ? QString::fromStdString(controller_.vehicles().back()->getPlate())
        : QString();
    displayResult(result, newPlate);
}

void MainWindow::parkSelected() {
    displayResult(controller_.parkVehicle(selectedVehiclePlate().toStdString(), selectedSpot_));
}

void MainWindow::removeSelected() {
    QString releasedPlate;
    if (const ParkingSpot* spot = controller_.lot().getSpot(selectedSpot_);
        spot && spot->isOccupied() && spot->getVehicle()) {
        releasedPlate = QString::fromStdString(spot->getVehicle()->getPlate());
    }
    const auto result = controller_.removeVehicle(selectedSpot_);
    displayResult(result, result.success ? releasedPlate : QString());
}

void MainWindow::startChargingSelected() {
    displayResult(controller_.startCharging(selectedSpot_));
}

void MainWindow::stopChargingSelected() {
    displayResult(controller_.stopCharging(selectedSpot_));
}