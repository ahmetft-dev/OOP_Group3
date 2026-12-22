#include "navigation/CollisionAvoidance.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double epsilon = 1e-9;

Vec2 limitSpeed(Vec2 v, double maxSpeed) {
    const double speed = v.length();
    return speed > maxSpeed && speed > 0.0 ? v * (maxSpeed / speed) : v;
}

double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
Vec2 heading(double angle) { return {std::cos(angle), std::sin(angle)}; }

struct Motion {
    Vec2 position;
    double angle;
    double speed;
};

// Mirrors the turnToward / sharp-turn braking / advanceSpeed structure in Core.
// This is a prediction, not a guarantee of exact Core trajectory equivalence.
void step(Motion& motion, Vec2 request, double maxSpeed, double turnRate,
          double acceleration, double dt) {
    request = limitSpeed(request, maxSpeed);
    const double requestedSpeed = request.length();
    double error = 0.0;
    if (requestedSpeed > epsilon) {
        error = std::remainder(std::atan2(request.y, request.x) - motion.angle, 2.0 * pi);
        motion.angle += std::clamp(error, -turnRate * dt, turnRate * dt);
    }
    const double factor = motion.speed > 1e-6 ?
        std::max(0.15, std::cos(std::min(std::abs(error), pi * 0.5))) : 1.0;
    const double targetSpeed = requestedSpeed * factor;
    const double nextSpeed = std::clamp(targetSpeed,
                                        std::max(0.0, motion.speed - acceleration * dt),
                                        motion.speed + acceleration * dt);
    const double travel = (motion.speed + nextSpeed) * 0.5 * dt;
    motion.position += heading(motion.angle) * travel;
    motion.speed = nextSpeed;
}

bool segmentHitsZone(Vec2 start, Vec2 end, const ZoneSpec& zone) {
    const Vec2 delta = end - start;
    if (zone.shape == ZoneShape::Circle) {
        const double sq = dot(delta, delta);
        const double t = sq > epsilon ? std::clamp(dot(zone.position - start, delta) / sq, 0.0, 1.0) : 0.0;
        return (start + delta * t).distanceTo(zone.position) <= zone.radius;
    }
    if (zone.shape == ZoneShape::Rectangle) {
        double lo = 0.0, hi = 1.0;
        const auto axis = [&](double p, double d, double a, double b) {
            if (std::abs(d) < epsilon) return p >= a && p <= b;
            double t0 = (a - p) / d, t1 = (b - p) / d;
            if (t0 > t1) std::swap(t0, t1);
            lo = std::max(lo, t0);
            hi = std::min(hi, t1);
            return lo <= hi;
        };
        return axis(start.x, delta.x, zone.position.x, zone.position.x + zone.width) &&
               axis(start.y, delta.y, zone.position.y, zone.position.y + zone.height);
    }
    return false;
}

bool validSegment(const WorldSnapshot& world, Vec2 start, Vec2 end) {
    // A default/empty map in unit tests means unspecified bounds.
    if (world.map.width > 0.0 && world.map.height > 0.0 &&
        (end.x < 0.0 || end.y < 0.0 || end.x >= world.map.width || end.y >= world.map.height)) return false;
    for (const auto& zone : world.obstacles) if (segmentHitsZone(start, end, zone)) return false;
    for (const auto& zone : world.noFlyZones) if (segmentHitsZone(start, end, zone)) return false;
    return true;
}

struct Evaluation {
    double minDistance = std::numeric_limits<double>::infinity();
    double risk = 0.0;
    double progress = 0.0;
    bool valid = true;
};
}

CollisionAvoidance::CollisionAvoidance(Config config) : config_(config) {
    if (!std::isfinite(config_.safeDistance) || config_.safeDistance <= 0.0 ||
        !std::isfinite(config_.lookAheadSeconds) || config_.lookAheadSeconds <= 0.0 ||
        !std::isfinite(config_.avoidanceWeight) || config_.avoidanceWeight < 0.0)
        throw std::invalid_argument("Invalid collision avoidance configuration");
}

void CollisionAvoidance::setMotionLimits(int id, MotionLimits limits) {
    if (!std::isfinite(limits.turnRate) || limits.turnRate <= 0.0 ||
        !std::isfinite(limits.acceleration) || limits.acceleration <= 0.0)
        throw std::invalid_argument("Invalid UAV motion limits");
    limits_[id] = limits;
}

void CollisionAvoidance::reset() {
    limits_.clear();
    decisions_.clear();
}

SteeringCommand CollisionAvoidance::calculate(const UAVSnapshot& self,
        const WorldSnapshot& world, Vec2 preferredVelocity, double dt) {
    if (!std::isfinite(self.maxSpeed) || self.maxSpeed < 0.0 ||
        !std::isfinite(self.headingRad) || !std::isfinite(self.velocity.x) ||
        !std::isfinite(self.velocity.y) || !std::isfinite(preferredVelocity.x) ||
        !std::isfinite(preferredVelocity.y) || !std::isfinite(dt) || dt <= 0.0)
        throw std::invalid_argument("Invalid steering input");
    // A controlled prediction buffer protects the 20-unit physical limit.
    const double guardDistance = config_.safeDistance + 2.0;
    preferredVelocity = limitSpeed(preferredVelocity, self.maxSpeed);
    // Static obstacles are handled by the route planner. Collision avoidance
    // must not override Core's waypoint following when no other UAV exists.
    const bool hasNeighbor = std::any_of(world.uavs.begin(), world.uavs.end(),
        [&](const UAVSnapshot& other) { return other.id != self.id; });
    if (!hasNeighbor) {
        decisions_.erase(self.id);
        return {self.id, preferredVelocity, false};
    }
    const MotionLimits own = limits_.count(self.id) ? limits_.at(self.id) : MotionLimits{};
    const double horizon = config_.lookAheadSeconds;
    const double sampleDt = std::min(0.05, dt);
    const int steps = std::max(1, static_cast<int>(std::ceil(horizon / sampleDt)));
    const double actualDt = horizon / steps;

    const auto evaluate = [&](Vec2 candidate) {
        Evaluation result;
        Motion selfMotion{self.position, self.headingRad, self.velocity.length()};
        std::vector<Motion> others;
        std::vector<Vec2> otherCommands;
        std::vector<MotionLimits> otherLimits;
        others.reserve(world.uavs.size());
        for (const auto& other : world.uavs) {
            if (other.id == self.id) continue;
            others.push_back({other.position, other.headingRad, other.velocity.length()});
            otherCommands.push_back(other.velocity);
            otherLimits.push_back(limits_.count(other.id) ? limits_.at(other.id) : MotionLimits{});
        }
        const Vec2 initialPosition = self.position;
        for (int i = 0; i < steps; ++i) {
            const Vec2 before = selfMotion.position;
            step(selfMotion, candidate, self.maxSpeed, own.turnRate, own.acceleration, actualDt);
            if (!validSegment(world, before, selfMotion.position)) result.valid = false;
            for (std::size_t j = 0; j < others.size(); ++j) {
                // The other aircraft is assumed to maintain its current velocity request.
                const auto& other = otherLimits[j];
                step(others[j], otherCommands[j], world.uavs.empty() ? 0.0 :
                     std::max(otherCommands[j].length(), others[j].speed),
                     other.turnRate, other.acceleration, actualDt);
                const double distance = selfMotion.position.distanceTo(others[j].position);
                result.minDistance = std::min(result.minDistance, distance);
                const double violation = std::max(0.0, guardDistance - distance);
                result.risk += violation * violation * actualDt;
            }
        }
        const Vec2 forward = preferredVelocity.length() > epsilon ?
            preferredVelocity.normalized() : heading(self.headingRad);
        result.progress = dot(selfMotion.position - initialPosition, forward);
        return result;
    };

    // Predict baseline using real turn and acceleration limits, not instantaneous velocity.
    const Evaluation baseline = evaluate(preferredVelocity);
    if (baseline.risk <= epsilon && baseline.minDistance >= guardDistance) {
        // Prediction past the current waypoint may leave the map, but static
        // obstacle avoidance belongs to A*/Core. Never hijack a safe route
        // merely because a straight-line, multi-second forecast is invalid.
        decisions_.erase(self.id);
        return {self.id, preferredVelocity, false};
    }

    // Include the preferred course, braking, and stable left/right alternatives.
    const Vec2 forward = preferredVelocity.length() > epsilon ?
        preferredVelocity.normalized() : heading(self.headingRad);
    const Vec2 left{-forward.y, forward.x};
    const double speed = std::min(self.maxSpeed,
        std::max(preferredVelocity.length(), self.maxSpeed * 0.5));
    struct Candidate { Vec2 velocity; int side; };
    const std::array<Candidate, 10> candidates{{
        {preferredVelocity, 0},
        {forward * (speed * 0.5), 0},
        {{0.0, 0.0}, 0},
        {limitSpeed(forward * (speed * 0.65) + left * (speed * 0.75), self.maxSpeed), 1},
        {limitSpeed(forward * (speed * 0.65) - left * (speed * 0.75), self.maxSpeed), -1},
        {left * speed, 1}, {left * (-speed), -1},
        {limitSpeed(forward * (speed * 0.25) + left * speed, self.maxSpeed), 1},
        {limitSpeed(forward * (speed * 0.25) - left * speed, self.maxSpeed), -1},
        {forward * (-speed * 0.5), 0}
    }};

    const auto old = decisions_.find(self.id);
    const int heldSide = old == decisions_.end() ? 0 : old->second.side;
    const double heldTime = old == decisions_.end() ? 0.0 : old->second.holdSeconds;
    bool found = false;
    Candidate best = candidates.front();
    Evaluation bestEval;
    double bestScore = -std::numeric_limits<double>::infinity();
    for (const auto& option : candidates) {
        const Evaluation value = evaluate(option.velocity);
        if (!value.valid) continue;
        // Integrated violation matters even if starting separation is already below 20.
        // Keep progress as a secondary goal and penalize reversals during a short hold.
        double score = -value.risk * 20.0 + value.progress * 0.12 +
                       std::min(value.minDistance, guardDistance) * 0.1;
        if (heldSide != 0 && option.side == heldSide) score += 2.0;
        if (heldSide != 0 && option.side == -heldSide && heldTime > 0.0) score -= 8.0;
        if (!found || score > bestScore) {
            found = true;
            best = option;
            bestEval = value;
            bestScore = score;
        }
    }
    if (!found) {
        // No legal predicted maneuver: do not claim a safe path. The existing
        // SteeringCommand API only exposes avoidanceActive, not safety status.
        decisions_.erase(self.id);
        return {self.id, {0.0, 0.0}, true};
    }
    (void)bestEval;
    if (best.side != 0) {
        if (heldSide == best.side) decisions_[self.id] = {best.side, std::max(0.0, heldTime - dt)};
        else decisions_[self.id] = {best.side, 0.5};
    } else if (heldTime > dt) {
        decisions_[self.id] = {heldSide, heldTime - dt};
    } else {
        decisions_.erase(self.id);
    }
    return {self.id, best.velocity, true};
}
