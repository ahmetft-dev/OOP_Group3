#include "ParkingLot.h"
#include "ElectricCar.h"

ParkingLot::ParkingLot() {
}

void ParkingLot::addSpot(SpotType type) {
    int newId = static_cast<int>(spots.size()) + 1;
    spots.emplace_back(newId, type);
}

bool ParkingLot::parkVehicle(Vehicle* vehicle, int spotId) {
    ParkingSpot* spot = getSpot(spotId);

    if (spot == nullptr) {
        return false;
    }

    return spot->park(vehicle);
}

Vehicle* ParkingLot::removeVehicle(int spotId) {
    ParkingSpot* spot = getSpot(spotId);

    if (spot == nullptr) {
        return nullptr;
    }

    return spot->removeVehicle();
}

bool ParkingLot::startCharging(int spotId) {
    ParkingSpot* spot = getSpot(spotId);

    if (spot == nullptr ||
        !spot->isOccupied() ||
        spot->getType() != SpotType::Electric) {
        return false;
    }

    ElectricCar* electricCar =
        dynamic_cast<ElectricCar*>(spot->getVehicle());

    if (electricCar == nullptr) {
        return false;
    }

    electricCar->startCharging();
    return true;
}

bool ParkingLot::stopCharging(int spotId) {
    ParkingSpot* spot = getSpot(spotId);

    if (spot == nullptr || !spot->isOccupied()) {
        return false;
    }

    ElectricCar* electricCar =
        dynamic_cast<ElectricCar*>(spot->getVehicle());

    if (electricCar == nullptr || !electricCar->isCharging()) {
        return false;
    }

    electricCar->stopCharging();
    return true;
}

ParkingSpot* ParkingLot::getSpot(int spotId) {
    if (spotId < 1 || spotId > static_cast<int>(spots.size())) {
        return nullptr;
    }

    return &spots[spotId - 1];
}

const ParkingSpot* ParkingLot::getSpot(int spotId) const {
    if (spotId < 1 || spotId > static_cast<int>(spots.size())) {
        return nullptr;
    }

    return &spots[spotId - 1];
}

const std::vector<ParkingSpot>& ParkingLot::getSpots() const {
    return spots;
}
