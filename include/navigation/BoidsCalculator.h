#ifndef BOIDS_CALCULATOR_H
#define BOIDS_CALCULATOR_H

#include "core/Types.h"

class BoidsCalculator {
public:
    struct Config {
        double perceptionRadius = 80.0;
        double separationRadius = 25.0;
        double separationWeight = 1.5;
        double alignmentWeight = 0.6;
        double cohesionWeight = 0.4;
    };
 
    BoidsCalculator() = default;
    explicit BoidsCalculator(Config config);

    Vec2 calculateAdjustment(const UAVSnapshot& self, const WorldSnapshot& world) const;

private:
    Config config_;
};

#endif
