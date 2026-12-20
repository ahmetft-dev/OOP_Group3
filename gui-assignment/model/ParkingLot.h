#ifndef PARKINGLOT_H
#define PARKINGLOT_H

#include <vector>
#include "ParkingSpot.h"

class ParkingLot {
private:
    std::vector<ParkingSpot> spots;

public:
    ParkingLot();

    void addSpot(SpotType type);

    bool parkVehicle(Vehicle* vehicle, int spotId);
    Vehicle* removeVehicle(int spotId);

    bool startCharging(int spotId);
    bool stopCharging(int spotId);

    ParkingSpot* getSpot(int spotId);
    const ParkingSpot* getSpot(int spotId) const;

    const std::vector<ParkingSpot>& getSpots() const;
};

#endif
