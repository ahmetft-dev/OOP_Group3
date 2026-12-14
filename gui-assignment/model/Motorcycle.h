#ifndef MOTORCYCLE_H
#define MOTORCYCLE_H

#include "Vehicle.h"

class Motorcycle : public Vehicle {
public:
    explicit Motorcycle(const std::string& plate);
    std::string getType() const override;
};

#endif
