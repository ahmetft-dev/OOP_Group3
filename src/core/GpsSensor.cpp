#include "core/GpsSensor.h"
#include <stdexcept>
#include <cmath>

using namespace std;

// Constructor
GpsSensor::GpsSensor(const Vec2& initialPosition) {
    update(initialPosition);
}

// Getter
Vec2 GpsSensor::getReportedPosition() const {
    return reportedPosition;
}

// Update GPS position
void GpsSensor::update(const Vec2& actualPosition) {
    if (!isfinite(actualPosition.x) ||
        !isfinite(actualPosition.y)) {

        throw invalid_argument("Invalid GPS position.");
    }

    reportedPosition = actualPosition;
}