#pragma once

#include "ParkingController.h"

#include <QMainWindow>
#include <QString>

class QLabel;
class QListWidget;
class QPushButton;
class LotCanvas;

class MainWindow final : public QMainWindow {
public:
    explicit MainWindow(QWidget* parent = nullptr);

private:
    static QString spotTypeLabel(SpotType type);
    static QString vehicleTypeLabel(const Vehicle* vehicle);

    void buildUi();
    void refreshUi();
    void refreshSelection();
    void selectSpot(int spotId);
    void displayResult(const ParkingController::Result& result);
    void addVehicle();
    void parkSelected();
    void removeSelected();
    void startChargingSelected();
    void stopChargingSelected();

    ParkingController controller_;
    int selectedSpot_ = 1;

    LotCanvas* canvas_ = nullptr;
    QListWidget* vehicleList_ = nullptr;
    QLabel* occupancyMetric_ = nullptr;
    QLabel* activeMetric_ = nullptr;
    QLabel* registeredMetric_ = nullptr;
    QLabel* selectedNumber_ = nullptr;
    QLabel* selectedType_ = nullptr;
    QLabel* selectedState_ = nullptr;
    QLabel* selectedPlate_ = nullptr;
    QLabel* registryEmpty_ = nullptr;
    QLabel* activityMessage_ = nullptr;
    QLabel* actionHint_ = nullptr;
    QPushButton* parkButton_ = nullptr;
    QPushButton* releaseButton_ = nullptr;
    QPushButton* startChargeButton_ = nullptr;
    QPushButton* stopChargeButton_ = nullptr;
};
