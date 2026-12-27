#ifndef COLLISION_AVOIDANCE_H
#define COLLISION_AVOIDANCE_H

#include "navigation/NavigationTypes.h"
#include <unordered_map>
#include <vector>

// What one steerable UAV would like to do this step, before traffic is considered.
struct SteeringIntent {
    int uavId = 0;
    Vec2 preferredVelocity;
    // Emit a command even when the preferred velocity is already safe
    // (formation control, leader pacing). Otherwise Core follows the route.
    bool alwaysCommand = false;
    // Waiting for an occupied target: hover, but still give way to others.
    bool holding = false;
    // Optional separation/cohesion suggestion used only while avoiding.
    Vec2 adjustment;
    // The preferred speed is a deliberate pace (formation leader): going
    // faster than it earns nothing, so avoidance does not run ahead.
    bool paced = false;
};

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

    // Decides every intent from ONE snapshot. A UAV is decided against the
    // commands already chosen this step and against the braking path of those
    // still undecided, so "everybody brakes next step" always stays safe.
    std::vector<SteeringCommand> resolve(const WorldSnapshot& world,
                                         const std::vector<SteeringIntent>& intents,
                                         double dt);

    // Single-UAV form: every other aircraft is left undecided.
    SteeringCommand calculate(const UAVSnapshot& self, const WorldSnapshot& world,
                              Vec2 preferredVelocity, double dt = 0.05);

private:
    struct Memory {
        int side = 0;
        double holdSeconds = 0.0;
        Vec2 target;
        double bestRemaining = -1.0;
        double stalledSeconds = 0.0;
        double grantSeconds = 0.0;      // temporary right of way
        double grantRemaining = 0.0;    // route length when it was granted
    };
    Config config_;
    std::unordered_map<int, MotionLimits> limits_;
    std::unordered_map<int, Memory> memory_;
};

#endif
