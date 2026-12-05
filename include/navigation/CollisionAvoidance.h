#ifndef COLLISION_AVOIDANCE_H
#define COLLISION_AVOIDANCE_H

#include "navigation/NavigationTypes.h"

class CollisionAvoidance {
public:
    struct Config {
        double safeDistance = 20.0;
        double lookAheadSeconds = 3.0;
        double avoidanceWeight = 1.5;
    };
 
    CollisionAvoidance() = default;
    explicit CollisionAvoidance(Config config);

    SteeringCommand calculate(const UAVSnapshot& self, const WorldSnapshot& world, Vec2 preferredVelocity) const;

private:
    Config config_;
};

#endif
