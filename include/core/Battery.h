#ifndef BATTERY_H
#define BATTERY_H

class Battery {
private:
    double capacityWh;
    double remainingWh;

public:
    // Constructor
    Battery(double capacityWh, double initialPercentage = 100.0);

    // Getters
    double getCapacityWh() const;
    double remainingEnergyWh() const;
    double percentage() const;

    // Energy consumption
    void consumeWh(double amount);

    // Battery status
    bool isLow(double reservePercent = 20.0) const;
    bool isEmpty() const;
};

#endif