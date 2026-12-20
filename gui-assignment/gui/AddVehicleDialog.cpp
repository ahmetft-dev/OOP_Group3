#include "AddVehicleDialog.h"
#include "Theme.h"

#include <QComboBox>
#include <QAbstractItemView>
#include <QListView>
#include <QPalette>
#include <QDialogButtonBox>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QVBoxLayout>

AddVehicleDialog::AddVehicleDialog(QWidget* parent) : QDialog(parent) {
    setWindowTitle("Register vehicle  /  PARK 01");
    setMinimumWidth(470);
    setMaximumWidth(600);
    setModal(true);
    setObjectName("registerDialog");
    setStyleSheet(ParkTheme::dialogStyle());
    setAttribute(Qt::WA_StyledBackground, true);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(31, 28, 31, 28);
    layout->setSpacing(13);

    auto* section = new QLabel("REGISTRY  /  NEW ENTRY", this);
    section->setObjectName("small");
    layout->addWidget(section);
    auto* heading = new QLabel("New vehicle", this);
    heading->setObjectName("heading");
    layout->addWidget(heading);
    auto* description = new QLabel("Add a vehicle to the registry. You can assign it to a bay afterwards.", this);
    description->setObjectName("helper");
    description->setWordWrap(true);
    layout->addWidget(description);
    layout->addSpacing(12);

    auto* plateLabel = new QLabel("LICENSE PLATE", this);
    plateLabel->setObjectName("fieldLabel");
    layout->addWidget(plateLabel);
    plateEdit_ = new QLineEdit(this);
    plateEdit_->setPlaceholderText("06 ABC 4545");
    plateEdit_->setMaxLength(24);
    plateEdit_->setClearButtonEnabled(true);
    layout->addWidget(plateEdit_);

    layout->addSpacing(8);
    auto* typeLabel = new QLabel("VEHICLE CATEGORY", this);
    typeLabel->setObjectName("fieldLabel");
    layout->addWidget(typeLabel);
    typeCombo_ = new QComboBox(this);
    typeCombo_->addItem("Standard car");
    typeCombo_->addItem("Electric car");
    typeCombo_->addItem("Motorcycle");
    // Force a Qt-rendered popup with an explicit light palette (including on macOS Dark Mode).
    auto* typeView = new QListView(typeCombo_);
    typeView->setUniformItemSizes(true);
    typeView->setSpacing(2);
    typeCombo_->setView(typeView);
    QPalette popup = typeView->palette();
    popup.setColor(QPalette::Base, QColor("#FFFFFF"));
    popup.setColor(QPalette::Text, QColor(ParkTheme::ink));
    popup.setColor(QPalette::Highlight, QColor(ParkTheme::ice));
    popup.setColor(QPalette::HighlightedText, QColor(ParkTheme::ink));
    typeView->setPalette(popup);
    typeView->setStyleSheet("QListView { background: #FFFFFF; color: #1A2730; border: 1px solid #B9C8D4; }"
                            "QListView::item { min-height: 32px; padding: 9px; }"
                            "QListView::item:selected { background: #B0CEE2; color: #1A2730; }");
    layout->addWidget(typeCombo_);

    auto* helper = new QLabel("Parking compatibility is checked by the supplied C++ model.", this);
    helper->setObjectName("helper");
    helper->setWordWrap(true);
    layout->addWidget(helper);
    layout->addSpacing(13);

    auto* rule = new QFrame(this);
    rule->setObjectName("separator");
    rule->setFixedHeight(1);
    layout->addWidget(rule);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel | QDialogButtonBox::Save, this);
    buttons->button(QDialogButtonBox::Save)->setText("ADD VEHICLE");
    buttons->button(QDialogButtonBox::Save)->setObjectName("save");
    buttons->button(QDialogButtonBox::Cancel)->setText("CANCEL");
    auto* save = buttons->button(QDialogButtonBox::Save);
    save->setEnabled(false);
    connect(plateEdit_, &QLineEdit::textChanged, this, [this, save](const QString& value) {
        save->setEnabled(!value.trimmed().isEmpty());
    });
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(buttons);

    plateEdit_->setFocus();
}

std::string AddVehicleDialog::plate() const { return plateEdit_->text().toStdString(); }

ParkingController::VehicleKind AddVehicleDialog::kind() const {
    switch (typeCombo_->currentIndex()) {
        case 1: return ParkingController::VehicleKind::ElectricCar;
        case 2: return ParkingController::VehicleKind::Motorcycle;
        default: return ParkingController::VehicleKind::Car;
    }
}
