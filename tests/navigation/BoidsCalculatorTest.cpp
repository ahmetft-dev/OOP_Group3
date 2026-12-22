#include "navigation/BoidsCalculator.h"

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
        UAVSnapshot self;
        self.id = 1;
        self.position = {50, 50};
        self.maxSpeed = 10;

        WorldSnapshot world;
        world.uavs = {self};

        BoidsCalculator boids;

        check(boids.calculateAdjustment(self, world).length() == 0.0, "No neighbors");

        UAVSnapshot neighbor = self;
        neighbor.id = 2;
        neighbor.position = {55, 50};

        world.uavs.push_back(neighbor);

        BoidsCalculator::Config config;
        config.separationWeight = 1.0;
        config.alignmentWeight = 0.0;
        config.cohesionWeight = 0.0;

        BoidsCalculator separation(config);

        check(separation.calculateAdjustment(self, world).x < 0.0, "Separation moves away");

        neighbor.position = self.position;
        world.uavs[1] = neighbor;

        check(separation.calculateAdjustment(self, world).y > 0.0, "Overlapping UAVs separate");

        neighbor.position = {90, 50};
        neighbor.velocity = {0, 8};
        world.uavs[1] = neighbor;

        config.separationWeight = 0.0;
        config.alignmentWeight = 1.0;

        BoidsCalculator alignment(config);

        check(alignment.calculateAdjustment(self, world).y > 0.0, "Alignment follows neighbor velocity");

        config.alignmentWeight = 0.0;
        config.cohesionWeight = 1.0;

        BoidsCalculator cohesion(config);

        check(cohesion.calculateAdjustment(self, world).x > 0.0, "Cohesion moves toward group");

        // Tiny differences must not create full-strength normalization chatter.
        neighbor.position = {90.0, 50.0};
        neighbor.velocity = {0.0, 1e-6};
        world.uavs[1] = neighbor;
        check(alignment.calculateAdjustment(self, world).length() < 0.001,
              "Very small velocity differences produce proportional adjustments");

        config.cohesionWeight = 1.0;
        config.alignmentWeight = 0.0;
        config.separationWeight = 0.0;
        BoidsCalculator smoothCohesion(config);
        neighbor.position = {50.000001, 50.0};
        world.uavs[1] = neighbor;
        check(smoothCohesion.calculateAdjustment(self, world).length() < 0.001,
              "Very small position differences produce proportional adjustments");

        neighbor.position = {200, 50};
        world.uavs[1] = neighbor;

        check(cohesion.calculateAdjustment(self, world).length() == 0.0, "Ignore distant neighbors");

        config.separationRadius = 90;

        bool rejected = false;

        try {
            BoidsCalculator invalid(config);
            (void)invalid;
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Invalid configuration rejected");

        std::cout << "BoidsCalculator tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr << "BoidsCalculator test failed: " << ex.what() << '\n';
        return 1;
    }
}
