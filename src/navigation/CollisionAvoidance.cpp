#include "navigation/CollisionAvoidance.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {

Vec2 limitSpeed(Vec2 velocity, double maxSpeed) {
    const double speed = velocity.length();
    return speed > maxSpeed && speed > 0.0 ? velocity * (maxSpeed / speed) : velocity;
}
 
}

CollisionAvoidance::CollisionAvoidance(Config config) : config_(config) {
    if (!std::isfinite(config_.safeDistance) || config_.safeDistance <= 0.0 ||
        !std::isfinite(config_.lookAheadSeconds) || config_.lookAheadSeconds <= 0.0 ||
        !std::isfinite(config_.avoidanceWeight) || config_.avoidanceWeight < 0.0) {
        throw std::invalid_argument("Invalid collision avoidance configuration");
    }
}
 
SteeringCommand CollisionAvoidance::calculate(const UAVSnapshot& self, const WorldSnapshot& world, Vec2 preferredVelocity) const {
    if (!std::isfinite(self.maxSpeed) || self.maxSpeed < 0.0 ||
        !std::isfinite(preferredVelocity.x) || !std::isfinite(preferredVelocity.y)) {
        throw std::invalid_argument("Invalid steering input");
    }

    preferredVelocity = limitSpeed(preferredVelocity, self.maxSpeed);

    Vec2 avoidance;
    bool active = false;

    for (const auto& other : world.uavs) {
        if (other.id == self.id) {
            continue;
        }

        const Vec2 relativePosition = other.position - self.position;
        const Vec2 relativeVelocity = other.velocity - preferredVelocity;

        const double speedSquared = relativeVelocity.x * relativeVelocity.x + relativeVelocity.y * relativeVelocity.y;
        const double projection = relativePosition.x * relativeVelocity.x + relativePosition.y * relativeVelocity.y;

        const double time = speedSquared > 1e-12 ? std::clamp(-projection / speedSquared, 0.0, config_.lookAheadSeconds) : 0.0;
        const Vec2 closest = relativePosition + relativeVelocity * time;
        const double distance = closest.length();

        if (!std::isfinite(distance) || distance >= config_.safeDistance) {
            continue;
        }

        Vec2 away = closest * -1.0;

        if (away.length() < 1e-9) {
            const Vec2 approach = preferredVelocity - other.velocity;
            away = {-approach.y, approach.x};

            if (away.length() < 1e-9) {
                away = self.id < other.id ? Vec2{0.0, 1.0} : Vec2{0.0, -1.0};
            }
        }

        avoidance += away.normalized() * ((config_.safeDistance - distance) / config_.safeDistance);
        active = true;
    }

    Vec2 desired = preferredVelocity;

    if (active && avoidance.length() > 0.0) {
        const double intensity = std::min(1.0, avoidance.length());
        desired += avoidance.normalized() * (self.maxSpeed * config_.avoidanceWeight * intensity);
    }

    return {self.id, limitSpeed(desired, self.maxSpeed), active};
}
