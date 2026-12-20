#ifndef CAR_H
#define CAR_H

#include "Vehicle.h"

class Car : public Vehicle {
public:
    explicit Car(const std::string& plate);
    std::string getType() const override;
};

#endif
