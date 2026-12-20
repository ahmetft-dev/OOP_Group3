#ifndef ELECTRICCAR_H
#define ELECTRICCAR_H

#include "Car.h"

class ElectricCar : public Car {
private:
    bool charging;

public:
    explicit ElectricCar(const std::string& plate);

    std::string getType() const override;

    bool isCharging() const;
    void startCharging();
    void stopCharging();
};

#endif
