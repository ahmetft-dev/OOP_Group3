#ifndef COLLISION_AVOIDANCE_H
#define COLLISION_AVOIDANCE_H

#include "navigation/NavigationTypes.h"
#include <unordered_map>

class CollisionAvoidance {
public:
    struct Config {
        double safeDistance = 20.0;
        double lookAheadSeconds = 3.0;
        double avoidanceWeight = 1.5;
    };
 
    CollisionAvoidance() = default;
    explicit CollisionAvoidance(Config config);

    struct MotionLimits {
        double turnRate = 3.14159265358979323846;
        double acceleration = 60.0;
    };

    void setMotionLimits(int id, MotionLimits limits);
    void reset();
    SteeringCommand calculate(const UAVSnapshot& self, const WorldSnapshot& world,
                              Vec2 preferredVelocity, double dt = 0.05);


private:
    struct Decision {
        int side = 0;
        double holdSeconds = 0.0;
    };
    Config config_;
    std::unordered_map<int, MotionLimits> limits_;
    std::unordered_map<int, Decision> decisions_;
};

#endif
