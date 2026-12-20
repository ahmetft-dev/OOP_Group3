#include "ParkingController.h"

#include "Car.h"
#include "ElectricCar.h"
#include "Motorcycle.h"

#include <algorithm>
#include <cctype>
#include <utility>

ParkingController::ParkingController() {
    for (int i = 0; i < 5; ++i) lot_.addSpot(SpotType::Car);
    for (int i = 0; i < 3; ++i) lot_.addSpot(SpotType::Motorcycle);
    for (int i = 0; i < 4; ++i) lot_.addSpot(SpotType::Electric);
}

std::string ParkingController::normalizedPlate(const std::string& input) {
    std::string normalized;
    for (unsigned char ch : input) {
        if (std::isspace(ch)) continue;
        if (!std::isalnum(ch)) return {};
        normalized.push_back(static_cast<char>(std::toupper(ch)));
    }
    return normalized;
}

Vehicle* ParkingController::findVehicle(const std::string& plate) const noexcept {
    const auto it = std::find_if(vehicles_.begin(), vehicles_.end(), [&](const auto& vehicle) {
        return vehicle->getPlate() == plate;
    });
    return it == vehicles_.end() ? nullptr : it->get();
}

ParkingController::Result ParkingController::addVehicle(const std::string& plate, VehicleKind kind) {
    const std::string normalized = normalizedPlate(plate);
    if (normalized.empty()) return {false, "Enter a plate using letters and numbers."};
    if (findVehicle(normalized)) return {false, "A vehicle with that plate already exists."};

    std::unique_ptr<Vehicle> vehicle;
    switch (kind) {
        case VehicleKind::Car: vehicle.reset(new Car(normalized)); break;
        case VehicleKind::ElectricCar: vehicle.reset(new ElectricCar(normalized)); break;
        case VehicleKind::Motorcycle: vehicle.reset(new Motorcycle(normalized)); break;
    }
    if (!vehicle) return {false, "Invalid vehicle type."};
    vehicles_.push_back(std::move(vehicle));
    return {true, "Vehicle registered: " + normalized};
}

int ParkingController::parkedSpotId(const Vehicle* vehicle) const noexcept {
    if (!vehicle) return -1;
    for (const ParkingSpot& spot : lot_.getSpots()) {
        if (spot.getVehicle() == vehicle) return spot.getId();
    }
    return -1;
}

ParkingController::Result ParkingController::parkVehicle(const std::string& plate, int spotId) {
    if (spotId <= 0) return {false, "Select a parking spot first."};
    Vehicle* vehicle = findVehicle(normalizedPlate(plate));
    if (!vehicle) return {false, "Select a registered vehicle first."};
    if (parkedSpotId(vehicle) >= 0) return {false, "This vehicle is already parked."};

    ParkingSpot* spot = lot_.getSpot(spotId);
    if (!spot) return {false, "The selected spot does not exist."};
    if (spot->isOccupied()) return {false, "This parking spot is occupied."};
    if (!lot_.parkVehicle(vehicle, spotId)) {
        return {false, "Incompatible spot: choose a spot allowed for this vehicle type."};
    }
    return {true, "Vehicle " + vehicle->getPlate() + " parked in spot " + std::to_string(spotId) + "."};
}

ParkingController::Result ParkingController::removeVehicle(int spotId) {
    if (spotId <= 0) return {false, "Select a parking spot first."};
    Vehicle* vehicle = lot_.removeVehicle(spotId);
    if (!vehicle) return {false, "The selected parking spot is already empty or invalid."};
    return {true, "Vehicle " + vehicle->getPlate() + " removed from spot " + std::to_string(spotId) + "."};
}

ParkingController::Result ParkingController::startCharging(int spotId) {
    if (spotId <= 0) return {false, "Select an electric parking spot first."};
    const ParkingSpot* spot = lot_.getSpot(spotId);
    if (!spot || spot->getType() != SpotType::Electric || !spot->isOccupied()) {
        return {false, "Charging requires an electric car parked in an electric spot."};
    }
    const auto* electric = dynamic_cast<const ElectricCar*>(spot->getVehicle());
    if (electric && electric->isCharging()) return {false, "This vehicle is already charging."};
    if (!lot_.startCharging(spotId)) return {false, "Charging is not allowed for this spot or vehicle."};
    return {true, "Charging started at spot " + std::to_string(spotId) + "."};
}

ParkingController::Result ParkingController::stopCharging(int spotId) {
    if (spotId <= 0 || !lot_.stopCharging(spotId)) {
        return {false, "No active charging session in the selected spot."};
    }
    return {true, "Charging stopped at spot " + std::to_string(spotId) + "."};
}
