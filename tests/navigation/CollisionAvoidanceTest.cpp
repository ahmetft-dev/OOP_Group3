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
        check(headOn.desiredVelocity.y > 0.0, "First UAV steers aside");
        check(headOn.desiredVelocity.length() <= first.maxSpeed + 1e-9, "Respect max speed");

        const auto opposite = avoidance.calculate(second, world, {-10, 0});

        check(opposite.avoidanceActive, "Second UAV detects encounter");
        check(opposite.desiredVelocity.y < 0.0, "Second UAV chooses opposite side");

        second.position = first.position;
        second.velocity = {0, 0};
        world.uavs[1] = second;

        const auto overlapping = avoidance.calculate(first, world, {0, 0});

        check(overlapping.avoidanceActive, "Detect overlapping UAVs");
        check(std::isfinite(overlapping.desiredVelocity.x) && std::isfinite(overlapping.desiredVelocity.y), "Finite avoidance command");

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
