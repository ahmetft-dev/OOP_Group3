#ifndef VEHICLE_H
#define VEHICLE_H

#include <string>

class Vehicle {
protected:
    std::string plate;

public:
    explicit Vehicle(const std::string& plate);
    virtual ~Vehicle() = default;

    std::string getPlate() const;
    virtual std::string getType() const = 0;
};

#endif
