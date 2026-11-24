#include "core/Battery.h"
#include <algorithm>
#include <stdexcept>
#include <cmath>

using namespace std;

// Constructor
Battery::Battery(double capacityWh, double initialPercentage)
    : capacityWh(capacityWh), remainingWh(0.0) {

    if (!isfinite(capacityWh) || capacityWh <= 0.0) {
        throw invalid_argument("Battery capacity must be positive.");
    }

    if (!isfinite(initialPercentage) ||
        initialPercentage < 0.0 ||
        initialPercentage > 100.0) {

        throw invalid_argument(
            "Battery percentage must be between 0 and 100."
        );
    }

    remainingWh = capacityWh * (initialPercentage / 100.0);
}

// Maximum capacity
double Battery::getCapacityWh() const {
    return capacityWh;
}

// Remaining energy
double Battery::remainingEnergyWh() const {
    return remainingWh;
}

// Calculate percentage
double Battery::percentage() const {
    return (remainingWh / capacityWh) * 100.0;
}

// Consume energy
void Battery::consumeWh(double amount) {
    if (!isfinite(amount) || amount < 0.0) {
        throw invalid_argument(
            "Energy consumption cannot be negative or non-finite."
        );
    }

    remainingWh = max(0.0, remainingWh - amount);
}

// Low battery control
bool Battery::isLow(double reservePercent) const {
    if (!isfinite(reservePercent) ||
        reservePercent < 0.0 ||
        reservePercent > 100.0) {

        throw invalid_argument("Invalid reserve percentage.");
    }

    return percentage() <= reservePercent;
}

// Empty battery control
bool Battery::isEmpty() const {
    return remainingWh <= 0.0;
}