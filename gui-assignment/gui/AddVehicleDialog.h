#pragma once

#include "ParkingController.h"

#include <QDialog>

class QComboBox;
class QLineEdit;

class AddVehicleDialog final : public QDialog {
public:
    explicit AddVehicleDialog(QWidget* parent = nullptr);

    std::string plate() const;
    ParkingController::VehicleKind kind() const;

private:
    QLineEdit* plateEdit_ = nullptr;
    QComboBox* typeCombo_ = nullptr;
};
