#ifndef PARKINGSPOT_H
#define PARKINGSPOT_H

#include "Vehicle.h"

enum class SpotType {
    Car,
    Motorcycle,
    Electric
};

class ParkingSpot {
private:
    int id;
    SpotType type;
    Vehicle* vehicle;

public:
    ParkingSpot(int id, SpotType type);

    int getId() const;
    SpotType getType() const;

    bool isOccupied() const;
    Vehicle* getVehicle() const;

    bool canPark(const Vehicle* vehicle) const;
    bool park(Vehicle* vehicle);
    Vehicle* removeVehicle();
};

#endif
