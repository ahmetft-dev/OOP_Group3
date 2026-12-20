#include "Car.h"

Car::Car(const std::string& plate)
    : Vehicle(plate) {
}

std::string Car::getType() const {
    return "Car";
}
