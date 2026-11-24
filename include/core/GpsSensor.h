#ifndef GPS_SENSOR_H
#define GPS_SENSOR_H

#include "Types.h"

class GpsSensor {
private:
    Vec2 reportedPosition;

public:
    // Constructor
    explicit GpsSensor(const Vec2& initialPosition = Vec2{});

    // Getter
    Vec2 getReportedPosition() const;

    // Update sensor data
    void update(const Vec2& actualPosition);
};

#endif