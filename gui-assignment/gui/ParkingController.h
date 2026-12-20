#pragma once

#include "ParkingLot.h"

#include <memory>
#include <string>
#include <vector>

class ParkingController {
public:
    enum class VehicleKind { Car, ElectricCar, Motorcycle };

    struct Result {
        bool success = false;
        std::string message;
    };

    ParkingController();

    Result addVehicle(const std::string& plate, VehicleKind kind);
    Result parkVehicle(const std::string& plate, int spotId);
    Result removeVehicle(int spotId);
    Result startCharging(int spotId);
    Result stopCharging(int spotId);

    const ParkingLot& lot() const noexcept { return lot_; }
    const std::vector<std::unique_ptr<Vehicle>>& vehicles() const noexcept { return vehicles_; }
    int parkedSpotId(const Vehicle* vehicle) const noexcept;

private:
    static std::string normalizedPlate(const std::string& input);
    Vehicle* findVehicle(const std::string& plate) const noexcept;

    ParkingLot lot_;
    std::vector<std::unique_ptr<Vehicle>> vehicles_;
};
