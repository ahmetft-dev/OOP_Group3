#include "navigation/BoidsCalculator.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

BoidsCalculator::BoidsCalculator(Config config) : config_(config) {
    if (!std::isfinite(config_.perceptionRadius) || config_.perceptionRadius <= 0.0 ||
        !std::isfinite(config_.separationRadius) || config_.separationRadius <= 0.0 ||
        config_.separationRadius > config_.perceptionRadius ||
        !std::isfinite(config_.separationWeight) || config_.separationWeight < 0.0 ||
        !std::isfinite(config_.alignmentWeight) || config_.alignmentWeight < 0.0 ||
        !std::isfinite(config_.cohesionWeight) || config_.cohesionWeight < 0.0) {
        throw std::invalid_argument("Invalid Boids configuration");
    }
}
 
Vec2 BoidsCalculator::calculateAdjustment(const UAVSnapshot& self, const WorldSnapshot& world) const {
    if (!std::isfinite(self.maxSpeed) || self.maxSpeed < 0.0) {
        throw std::invalid_argument("Invalid UAV max speed");
    }

    if (self.maxSpeed == 0.0) {
        return {};
    }

    Vec2 separation;
    Vec2 velocitySum;
    Vec2 positionSum;
    int neighbors = 0;

    for (const auto& other : world.uavs) {
        if (other.id == self.id) {
            continue;
        }

        const Vec2 difference = self.position - other.position;
        const double distance = difference.length();

        if (!std::isfinite(distance) || distance > config_.perceptionRadius) {
            continue;
        }

        if (distance < config_.separationRadius) {
            if (distance > 1e-9) {
                separation += difference * (1.0 / (distance * distance));
            } else {
                separation += self.id < other.id ? Vec2{0.0, 1.0} : Vec2{0.0, -1.0};
            }
        }

        velocitySum += other.velocity;
        positionSum += other.position;
        ++neighbors;
    }

    if (neighbors == 0) {
        return {};
    }

    const Vec2 avgVelocity = velocitySum * (1.0 / neighbors);
    const Vec2 avgPosition = positionSum * (1.0 / neighbors);

    // Normalizing arbitrarily small errors causes full-strength steering chatter.
    // Proportional responses vanish smoothly as alignment/cohesion errors vanish.
    const Vec2 velocityError = avgVelocity - self.velocity;
    const Vec2 positionError = avgPosition - self.position;
    const double velocityScale = std::max(1.0, self.maxSpeed * 0.25);
    const double positionScale = std::max(1.0, config_.perceptionRadius * 0.25);

    Vec2 adjustment = separation.normalized() * config_.separationWeight;
    adjustment += velocityError * (config_.alignmentWeight /
                                   std::max(velocityScale, velocityError.length()));
    adjustment += positionError * (config_.cohesionWeight /
                                   std::max(positionScale, positionError.length()));

    const double length = adjustment.length();

    if (length > 1.0) {
        adjustment = adjustment * (1.0 / length);
    }

    return adjustment * self.maxSpeed;
}
