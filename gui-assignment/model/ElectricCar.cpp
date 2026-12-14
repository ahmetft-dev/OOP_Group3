#include "ElectricCar.h"

ElectricCar::ElectricCar(const std::string& plate)
    : Car(plate), charging(false) {
}

std::string ElectricCar::getType() const {
    return "Electric Car";
}

bool ElectricCar::isCharging() const {
    return charging;
}

void ElectricCar::startCharging() {
    charging = true;
}

void ElectricCar::stopCharging() {
    charging = false;
}
