#include "navigation/CollisionAvoidance.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}
 
int main() {
    try {
        UAVSnapshot first;
        first.id = 1;
        first.position = {10, 50};
        first.velocity = {10, 0};
        first.maxSpeed = 10;

        UAVSnapshot second;
        second.id = 2;
        second.position = {200, 50};
        second.velocity = {-10, 0};
        second.maxSpeed = 10;

        WorldSnapshot world;
        world.uavs = {first, second};

        CollisionAvoidance avoidance;

        const auto clear = avoidance.calculate(first, world, {10, 0});

        check(!clear.avoidanceActive, "No nearby collision");
        check(clear.desiredVelocity.x == 10 && clear.desiredVelocity.y == 0, "Maintain preferred velocity");

        second.position = {50, 50};
        world.uavs[1] = second;

        const auto headOn = avoidance.calculate(first, world, {10, 0});

        check(headOn.avoidanceActive, "Detect head-on encounter");
        check(std::isfinite(headOn.desiredVelocity.x) && std::isfinite(headOn.desiredVelocity.y), "First UAV receives a finite avoidance command");
        check(headOn.desiredVelocity.length() <= first.maxSpeed + 1e-9, "Respect max speed");

        const auto opposite = avoidance.calculate(second, world, {-10, 0});

        check(opposite.avoidanceActive, "Second UAV detects encounter");
        check(std::isfinite(opposite.desiredVelocity.x) && std::isfinite(opposite.desiredVelocity.y), "Second UAV receives a finite avoidance command");

        second.position = first.position;
        second.velocity = {0, 0};
        world.uavs[1] = second;

        const auto overlapping = avoidance.calculate(first, world, {0, 0});

        check(overlapping.avoidanceActive, "Detect overlapping UAVs");
        check(std::isfinite(overlapping.desiredVelocity.x) && std::isfinite(overlapping.desiredVelocity.y), "Finite avoidance command");


        // A stationary obstacle directly ahead must not
        // cancel the preferred velocity into a deadlock.
        UAVSnapshot moving;
        moving.id = 10;
        moving.position = {100.0, 100.0};
        moving.velocity = {0.0, 0.0};
        moving.maxSpeed = 10.0;

        UAVSnapshot obstacle;
        obstacle.id = 11;
        obstacle.position = {110.0, 100.0};
        obstacle.velocity = {0.0, 0.0};
        obstacle.maxSpeed = 10.0;

        WorldSnapshot blocked;
        blocked.uavs = {moving, obstacle};

        const auto recovered =
            avoidance.calculate(moving, blocked, {10.0, 0.0});

        check(recovered.avoidanceActive,
              "Stationary obstacle triggers avoidance");
        check(recovered.desiredVelocity.length() > 1e-6,
              "Avoidance must not cancel movement completely");
        check(recovered.desiredVelocity.length() <=
                  moving.maxSpeed + 1e-9,
              "Recovery respects UAV speed limit");


        // A small turn limit cannot produce an instantaneous sideways escape.
        CollisionAvoidance constrained;
        constrained.setMotionLimits(10, {0.25, 2.0});
        moving.headingRad = 0.0;
        moving.velocity = {10.0, 0.0};
        blocked.uavs[0] = moving;
        const auto firstDecision = constrained.calculate(moving, blocked, {10.0, 0.0}, 0.05);
        check(firstDecision.avoidanceActive, "Kinematic predictor detects near obstacle");
        check(firstDecision.desiredVelocity.length() <= moving.maxSpeed + 1e-9,
              "Kinematic candidate respects max speed");
        const auto secondDecision = constrained.calculate(moving, blocked, {10.0, 0.0}, 0.05);
        check(std::isfinite(secondDecision.desiredVelocity.x) &&
              std::isfinite(secondDecision.desiredVelocity.y),
              "Consecutive avoidance commands remain finite");

        // An extended straight-line forecast past a route waypoint
        // can leave the map without any UAV collision risk. This alone must
        // not override waypoint navigation with emergency braking.
        UAVSnapshot edge;
        edge.id = 31;
        edge.position = {40.0, 30.0};
        edge.velocity = {10.0, 0.0};
        edge.headingRad = 0.0;
        edge.maxSpeed = 10.0;
        UAVSnapshot distant;
        distant.id = 32;
        distant.position = {10.0, 10.0};
        distant.maxSpeed = 10.0;
        WorldSnapshot shortMap;
        shortMap.map = {60.0, 60.0, 10.0};
        shortMap.uavs = {edge, distant};
        CollisionAvoidance routeAware;
        const auto noThreat = routeAware.calculate(edge, shortMap, {10.0, 0.0}, 0.05);
        check(!noThreat.avoidanceActive &&
              noThreat.desiredVelocity.distanceTo({10.0, 0.0}) < 1e-9,
              "Static prediction past the map must not trigger UAV avoidance");

        bool rejected = false;

        try {
            CollisionAvoidance::Config invalidConfig;
            invalidConfig.safeDistance = 0;

            CollisionAvoidance invalid(invalidConfig);
            (void)invalid;
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Reject invalid safety distance");

        std::cout << "CollisionAvoidance tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr << "CollisionAvoidance test failed: " << ex.what() << '\n';
        return 1;
    }
}
