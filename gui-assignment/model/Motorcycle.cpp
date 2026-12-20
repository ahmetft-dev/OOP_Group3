#include "Motorcycle.h"

Motorcycle::Motorcycle(const std::string& plate)
    : Vehicle(plate) {
}

std::string Motorcycle::getType() const {
    return "Motorcycle";
}
