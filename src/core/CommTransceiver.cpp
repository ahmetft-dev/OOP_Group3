#include "core/CommTransceiver.h"
#include <stdexcept>
#include <cmath>

using namespace std;

// Constructor
CommTransceiver::CommTransceiver(double range) {
    setRange(range);
}

// Getter
double CommTransceiver::getRange() const {
    return range;
}

// Setter
void CommTransceiver::setRange(double newRange) {
    if (!isfinite(newRange) || newRange <= 0.0) {
        throw invalid_argument(
            "Communication range must be positive."
        );
    }

    range = newRange;
}