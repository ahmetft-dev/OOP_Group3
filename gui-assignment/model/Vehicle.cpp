#include "Vehicle.h"

Vehicle::Vehicle(const std::string& plate)
    : plate(plate) {
}

std::string Vehicle::getPlate() const {
    return plate;
}
