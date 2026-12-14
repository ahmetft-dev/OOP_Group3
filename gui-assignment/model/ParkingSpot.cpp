#include "ParkingSpot.h"
#include "Car.h"
#include "ElectricCar.h"
#include "Motorcycle.h"

ParkingSpot::ParkingSpot(int id, SpotType type)
    : id(id), type(type), vehicle(nullptr) {
}

int ParkingSpot::getId() const {
    return id;
}

SpotType ParkingSpot::getType() const {
    return type;
}

bool ParkingSpot::isOccupied() const {
    return vehicle != nullptr;
}

Vehicle* ParkingSpot::getVehicle() const {
    return vehicle;
}

bool ParkingSpot::canPark(const Vehicle* vehicle) const {
    if (vehicle == nullptr || isOccupied()) {
        return false;
    }

    switch (type) {
        case SpotType::Car:
            // ElectricCar is also a Car, so both Car and ElectricCar can park here.
            return dynamic_cast<const Car*>(vehicle) != nullptr;

        case SpotType::Motorcycle:
            return dynamic_cast<const Motorcycle*>(vehicle) != nullptr;

        case SpotType::Electric:
            return dynamic_cast<const ElectricCar*>(vehicle) != nullptr;
    }

    return false;
}

bool ParkingSpot::park(Vehicle* vehicle) {
    if (!canPark(vehicle)) {
        return false;
    }

    this->vehicle = vehicle;
    return true;
}

Vehicle* ParkingSpot::removeVehicle() {
    if (vehicle == nullptr) {
        return nullptr;
    }

    // An electric vehicle must stop charging before leaving the spot.
    ElectricCar* electricCar = dynamic_cast<ElectricCar*>(vehicle);
    if (electricCar != nullptr) {
        electricCar->stopCharging();
    }

    Vehicle* removedVehicle = vehicle;
    vehicle = nullptr;

    return removedVehicle;
}
