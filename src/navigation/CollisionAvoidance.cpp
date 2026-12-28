#include "navigation/CollisionAvoidance.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double epsilon = 1e-9;
// Added to the 20-unit limit to absorb the difference between this prediction
// and Core's route following within a single step.
constexpr double guardMargin = 0.3;
constexpr double comfortMargin = 12.0;
constexpr double predictionStep = 0.1;
// Aircraft farther apart than this cannot interact before the next decisions.
constexpr double interactionRange = 110.0;
constexpr double grantAfter = 3.0;
constexpr double grantDuration = 8.0;
constexpr double yieldRange = 90.0;
constexpr double detourCell = 6.0;

double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
Vec2 heading(double angle) { return {std::cos(angle), std::sin(angle)}; }
Vec2 rotate(Vec2 v, double angle) {
    return {v.x * std::cos(angle) - v.y * std::sin(angle),
            v.x * std::sin(angle) + v.y * std::cos(angle)};
}
Vec2 limitSpeed(Vec2 v, double maxSpeed) {
    const double speed = v.length();
    return speed > maxSpeed && speed > 0.0 ? v * (maxSpeed / speed) : v;
}

// Older snapshots have no landedAtBase. Only a real landing removes traffic.
template <class T, class = void> struct HasLandedFlag : std::false_type {};
template <class T>
struct HasLandedFlag<T, std::void_t<decltype(std::declval<T>().landedAtBase)>> : std::true_type {};
template <class Snapshot> bool isLanded(const Snapshot& uav) {
    if constexpr (HasLandedFlag<Snapshot>::value) return uav.landedAtBase;
    else return false;
}

struct Motion {
    Vec2 position;
    double angle = 0.0;
    double speed = 0.0;
};

Motion motionOf(const UAVSnapshot& uav) {
    const double speed = uav.velocity.length();
    return {uav.position,
            speed > 1e-6 ? std::atan2(uav.velocity.y, uav.velocity.x) : uav.headingRad, speed};
}

// Mirrors Core's steering update: turn, brake ahead of sharp turns, accelerate.
Motion steer(Motion m, Vec2 request, double maxSpeed, CollisionAvoidance::MotionLimits limits,
             double dt) {
    request = limitSpeed(request, maxSpeed);
    double controlled = request.length();
    if (controlled > epsilon) {
        const double error = std::remainder(std::atan2(request.y, request.x) - m.angle, 2.0 * pi);
        m.angle += std::clamp(error, -limits.turnRate * dt, limits.turnRate * dt);
        if (m.speed > 1e-6)
            controlled *= std::max(0.15, std::cos(std::min(std::abs(error), pi * 0.5)));
    }
    const double next = std::clamp(controlled, std::max(0.0, m.speed - limits.acceleration * dt),
                                   m.speed + limits.acceleration * dt);
    m.position += heading(m.angle) * ((m.speed + next) * 0.5 * dt);
    m.speed = next;
    return m;
}

// A trajectory sampled at common times: now, after this step, then braking.
using Trail = std::vector<Vec2>;

Trail brakingTrail(Vec2 start, Motion after, double acceleration,
                   const std::vector<double>& times) {
    Trail trail;
    trail.reserve(times.size());
    trail.push_back(start);
    const Vec2 direction = heading(after.angle);
    const double stopTime = after.speed / acceleration;
    for (std::size_t i = 1; i < times.size(); ++i) {
        const double t = std::min(times[i] - times[1], stopTime);
        trail.push_back(after.position +
                        direction * (after.speed * t - 0.5 * acceleration * t * t));
    }
    return trail;
}

// Uncontrollable aircraft (return to base) keep flying their route.
Trail routeTrail(const UAVSnapshot& uav, double acceleration, const std::vector<double>& times) {
    Trail trail;
    trail.reserve(times.size());
    Vec2 position = uav.position;
    double speed = uav.velocity.length();
    std::size_t next = 0;
    double previous = 0.0;
    for (const double time : times) {
        const double dt = time - previous;
        previous = time;
        if (speed > 1e-6) speed = std::min(uav.maxSpeed, speed + acceleration * dt);
        double travel = speed * dt;
        while (travel > 0.0 && next < uav.plannedPath.size()) {
            const Vec2 delta = uav.plannedPath[next] - position;
            const double length = delta.length();
            if (length <= travel) {
                position = uav.plannedPath[next++];
                travel -= length;
            } else {
                position += delta * (travel / length);
                travel = 0.0;
            }
        }
        trail.push_back(position);
    }
    return trail;
}

// Closest approach of two trajectories, including between samples.
double closest(const Trail& a, const Trail& b) {
    double result = a.front().distanceTo(b.front());
    for (std::size_t i = 1; i < a.size(); ++i) {
        const Vec2 from = a[i - 1] - b[i - 1];
        const Vec2 delta = (a[i] - b[i]) - from;
        const double squared = dot(delta, delta);
        const double t = squared > epsilon ? std::clamp(-dot(from, delta) / squared, 0.0, 1.0) : 0.0;
        result = std::min(result, (from + delta * t).length());
    }
    return result;
}

// Steering keeps this far from walls: an avoiding UAV left grazing a corner
// can no longer be moved by Core.
constexpr double wallClearance = 3.0;

bool insideZone(Vec2 p, const ZoneSpec& zone, double margin) {
    if (zone.shape == ZoneShape::Circle) return p.distanceTo(zone.position) <= zone.radius + margin;
    return p.x >= zone.position.x - margin && p.x <= zone.position.x + zone.width + margin &&
           p.y >= zone.position.y - margin && p.y <= zone.position.y + zone.height + margin;
}

bool legalPoint(const WorldSnapshot& world, Vec2 p, double margin = 0.0) {
    // A default/empty map in unit tests means unspecified bounds.
    if (world.map.width > 0.0 && world.map.height > 0.0 &&
        (p.x < 0.0 || p.y < 0.0 || p.x >= world.map.width || p.y >= world.map.height))
        return false;
    for (const auto& zone : world.obstacles) if (insideZone(p, zone, margin)) return false;
    for (const auto& zone : world.noFlyZones) if (insideZone(p, zone, margin)) return false;
    return true;
}

double segmentDistance(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 delta = b - a;
    const double squared = dot(delta, delta);
    const double t = squared > epsilon ? std::clamp(dot(p - a, delta) / squared, 0.0, 1.0) : 0.0;
    return p.distanceTo(a + delta * t);
}

// Exact test: even a 0.1-unit clip of a corner makes Core refuse the move.
bool crossesZone(Vec2 a, Vec2 b, const ZoneSpec& zone) {
    if (zone.shape == ZoneShape::Circle)
        return segmentDistance(zone.position, a, b) <= zone.radius;
    double enter = 0.0, leave = 1.0;
    const auto axis = [&](double from, double move, double low, double high) {
        if (std::abs(move) < epsilon) return from >= low && from <= high;
        const double first = (low - from) / move, second = (high - from) / move;
        enter = std::max(enter, std::min(first, second));
        leave = std::min(leave, std::max(first, second));
        return enter <= leave;
    };
    return axis(a.x, b.x - a.x, zone.position.x, zone.position.x + zone.width) &&
           axis(a.y, b.y - a.y, zone.position.y, zone.position.y + zone.height);
}

bool legalSegment(const WorldSnapshot& world, Vec2 a, Vec2 b) {
    if (!legalPoint(world, a) || !legalPoint(world, b)) return false;
    for (const auto& zone : world.obstacles) if (crossesZone(a, b, zone)) return false;
    for (const auto& zone : world.noFlyZones) if (crossesZone(a, b, zone)) return false;
    return true;
}

double radarCost(const WorldSnapshot& world, Vec2 p) {
    double cost = 0.0;
    for (const auto& threat : world.threats)
        if (p.distanceTo(threat.center) <= threat.radius) cost += threat.cost;
    return cost;
}

double remainingRoute(const UAVSnapshot& uav) {
    double length = 0.0;
    Vec2 previous = uav.position;
    for (const Vec2 waypoint : uav.plannedPath) {
        length += previous.distanceTo(waypoint);
        previous = waypoint;
    }
    return length;
}

bool clearOf(Vec2 a, Vec2 b, const std::vector<Vec2>& parked, double radius) {
    return std::all_of(parked.begin(), parked.end(), [&](Vec2 p) {
        return segmentDistance(p, a, b) >= radius;
    });
}

// Short temporary route around aircraft that are not moving. Returns the point
// to fly towards now, or the start when no local route exists.
Vec2 detourPoint(const WorldSnapshot& world, Vec2 start, Vec2 goal,
                 const std::vector<Vec2>& parked, double radius) {
    constexpr double margin = 90.0;
    const double left = std::min(start.x, goal.x) - margin;
    const double top = std::min(start.y, goal.y) - margin;
    const int columns = static_cast<int>((std::abs(goal.x - start.x) + 2 * margin) / detourCell) + 1;
    const int rows = static_cast<int>((std::abs(goal.y - start.y) + 2 * margin) / detourCell) + 1;
    if (columns * rows > 40000) return start;
    const auto point = [&](int index) {
        return Vec2{left + (index % columns) * detourCell, top + (index / columns) * detourCell};
    };
    const auto cellOf = [&](Vec2 p) {
        return static_cast<int>(std::lround((p.y - top) / detourCell)) * columns +
               static_cast<int>(std::lround((p.x - left) / detourCell));
    };
    const int first = cellOf(start);
    const int last = cellOf(goal);
    std::vector<double> cost(static_cast<std::size_t>(columns * rows),
                             std::numeric_limits<double>::infinity());
    std::vector<int> parent(cost.size(), -1);
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>,
                        std::greater<std::pair<double, int>>> open;
    cost[static_cast<std::size_t>(first)] = 0.0;
    open.push({0.0, first});
    int reached = -1;
    while (!open.empty()) {
        const int current = open.top().second;
        open.pop();
        if (current == last || point(current).distanceTo(goal) <= detourCell) {
            reached = current;
            break;
        }
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                const int x = current % columns + dx;
                const int y = current / columns + dy;
                if ((dx == 0 && dy == 0) || x < 0 || y < 0 || x >= columns || y >= rows) continue;
                const int next = y * columns + x;
                const Vec2 to = point(next);
                // Keep off walls, except while leaving one.
                if (!legalPoint(world, to, to.distanceTo(start) > 2.0 * detourCell ? wallClearance : 0.0))
                    continue;
                bool blocked = false;
                for (const Vec2 p : parked) {
                    const double distance = to.distanceTo(p);
                    // Already inside: only outward cells are usable.
                    if (distance < radius && distance <= start.distanceTo(p)) blocked = true;
                }
                if (blocked) continue;
                const double value = cost[static_cast<std::size_t>(current)] +
                    ((dx && dy) ? 1.41421356 : 1.0) * detourCell *
                        (1.0 + radarCost(world, to));
                if (value < cost[static_cast<std::size_t>(next)]) {
                    cost[static_cast<std::size_t>(next)] = value;
                    parent[static_cast<std::size_t>(next)] = current;
                    open.push({value + to.distanceTo(goal), next});
                }
            }
        }
    }
    if (reached < 0) return start;
    std::vector<Vec2> route{goal};
    for (int at = reached; at >= 0 && at != first; at = parent[static_cast<std::size_t>(at)])
        route.push_back(point(at));
    // Farthest route point visible from here, so the UAV does not zig-zag.
    for (const Vec2 candidate : route) {
        const bool visible = clearOf(start, candidate, parked, radius) &&
                             legalSegment(world, start, candidate);
        if (visible && candidate.distanceTo(start) > 1.0) return candidate;
    }
    return route.back();
}

struct Action {
    Vec2 velocity;
    bool command = true;
    bool avoidance = true;
    bool alongRoute = false;
    int side = 0;
    double preference = 0.0;
    // Turn on the spot first: a UAV at rest otherwise creeps along its old
    // heading, straight into whatever it is trying to leave.
    Vec2 pivotTo{};
};

// The step(s) Core may perform for one action. Route following near a corner
// can rotate either way, so every variant has to be safe.
std::vector<Motion> outcomes(const UAVSnapshot& uav, const Action& action,
                             CollisionAvoidance::MotionLimits limits, double dt) {
    const Motion now = motionOf(uav);
    if (!action.alongRoute) return {steer(now, action.velocity, uav.maxSpeed, limits, dt)};
    const Vec2 offset = uav.plannedPath.front() - uav.position;
    const double bearing = std::atan2(offset.y, offset.x);
    const bool aligned = std::abs(std::remainder(bearing - now.angle, 2.0 * pi)) < 1e-6;
    std::vector<Motion> result;
    if (now.speed <= 1e-6) {
        // At rest Core turns in place before it translates.
        Motion start = now;
        const double error = std::remainder(bearing - now.angle, 2.0 * pi);
        start.angle += std::clamp(error, -limits.turnRate * dt, limits.turnRate * dt);
        const bool turned = std::abs(error) <= limits.turnRate * dt;
        result.push_back(turned ? steer(start, action.velocity, uav.maxSpeed, limits, dt) : start);
        return result;
    }
    const double speed = action.velocity.length();
    const double next = std::clamp(speed, std::max(0.0, now.speed - limits.acceleration * dt),
                                   now.speed + limits.acceleration * dt);
    for (const double turn : {0.0, limits.turnRate, -limits.turnRate}) {
        if (turn != 0.0 && aligned && offset.length() > 2.0 * uav.maxSpeed) continue;
        Motion m = now;
        m.angle += turn * dt;
        m.position += heading(m.angle) * ((now.speed + (aligned ? next : now.speed)) * 0.5 * dt);
        m.speed = aligned ? next : now.speed;
        result.push_back(m);
    }
    return result;
}
} // namespace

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
    memory_.clear();
}

SteeringCommand CollisionAvoidance::calculate(const UAVSnapshot& self, const WorldSnapshot& world,
                                              Vec2 preferredVelocity, double dt) {
    if (!std::isfinite(self.maxSpeed) || self.maxSpeed < 0.0 ||
        !std::isfinite(self.headingRad) || !std::isfinite(self.velocity.x) ||
        !std::isfinite(self.velocity.y) || !std::isfinite(preferredVelocity.x) ||
        !std::isfinite(preferredVelocity.y) || !std::isfinite(dt) || dt <= 0.0)
        throw std::invalid_argument("Invalid steering input");
    WorldSnapshot view = world;
    const auto own = std::find_if(view.uavs.begin(), view.uavs.end(),
        [&](const UAVSnapshot& u) { return u.id == self.id; });
    if (own == view.uavs.end()) view.uavs.push_back(self);
    else *own = self;
    const Vec2 preferred = limitSpeed(preferredVelocity, self.maxSpeed);
    const auto commands = resolve(view, {{self.id, preferred, false, false, {}}}, dt);
    return commands.empty() ? SteeringCommand{self.id, preferred, false} : commands.front();
}

std::vector<SteeringCommand> CollisionAvoidance::resolve(
    const WorldSnapshot& world, const std::vector<SteeringIntent>& intents, double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) throw std::invalid_argument("Invalid steering step");
    const double guard = config_.safeDistance + guardMargin;
    const double comfort = config_.safeDistance + comfortMargin;
    const auto limitsOf = [this](int id) {
        const auto found = limits_.find(id);
        return found == limits_.end() ? MotionLimits{} : found->second;
    };

    // Common sample times for the hard check: long enough for anyone to stop.
    double stopWindow = predictionStep;
    for (const auto& uav : world.uavs)
        stopWindow = std::max(stopWindow,
            std::max(uav.maxSpeed, uav.velocity.length()) / limitsOf(uav.id).acceleration);
    std::vector<double> times{0.0, dt};
    for (double t = predictionStep; t < stopWindow + predictionStep; t += predictionStep)
        times.push_back(dt + t);
    std::vector<double> aheadTimes;
    for (double t = 0.0; t <= config_.lookAheadSeconds + epsilon; t += 0.2) aheadTimes.push_back(t);

    struct Agent {
        const UAVSnapshot* uav = nullptr;
        const SteeringIntent* intent = nullptr;
        Trail committed;          // stop-safe path used by the hard check
        Vec2 velocity;            // expected velocity used by the soft forecast
        double priority = 0.0;
    };
    std::vector<Agent> agents;
    for (const auto& uav : world.uavs) {
        if (isLanded(uav)) continue;
        Agent agent;
        agent.uav = &uav;
        agent.velocity = uav.velocity;
        for (const auto& intent : intents)
            if (intent.uavId == uav.id) agent.intent = &intent;
        const double acceleration = limitsOf(uav.id).acceleration;
        if (!agent.intent && uav.flightMode == FlightMode::ReturningHome) {
            agent.committed = routeTrail(uav, acceleration, times);
        } else {
            const Motion after = steer(motionOf(uav), {}, uav.maxSpeed, limitsOf(uav.id), dt);
            agent.committed = brakingTrail(uav.position, after, acceleration, times);
        }
        if (agent.intent) {
            // Sliding progress: who has not shortened its route recently?
            Memory& memory = memory_[uav.id];
            const double remaining = remainingRoute(uav);
            if (memory.bestRemaining < 0.0 || memory.target.distanceTo(uav.target) > 1e-6 ||
                remaining < memory.bestRemaining - 5.0) {
                memory.target = uav.target;
                memory.bestRemaining = remaining;
                memory.stalledSeconds = 0.0;
            } else if (!agent.intent->holding &&
                       // A follower flies its slot, not its route: it is only
                       // blocked when it is hardly moving at all.
                       (!agent.intent->alwaysCommand || uav.velocity.length() < 3.0)) {
                memory.stalledSeconds += dt;
            }
            if (memory.grantSeconds > 0.0) {
                memory.grantSeconds -= dt;
                if (remaining < memory.grantRemaining - 40.0) memory.grantSeconds = 0.0;
                // Used up: queue behind the others before asking again.
                if (memory.grantSeconds <= 0.0) memory.stalledSeconds = 0.0;
            }
        }
        agents.push_back(std::move(agent));
    }
    // Right of way for blocked aircraft: one per neighbourhood, held long
    // enough to get through, longest-blocked first.
    std::vector<const Agent*> waiting;
    for (const auto& agent : agents)
        if (agent.intent && !agent.intent->holding &&
            memory_[agent.uav->id].stalledSeconds > grantAfter) waiting.push_back(&agent);
    std::sort(waiting.begin(), waiting.end(), [this](const Agent* a, const Agent* b) {
        const double left = memory_[a->uav->id].stalledSeconds;
        const double right = memory_[b->uav->id].stalledSeconds;
        return left != right ? left > right : a->uav->id < b->uav->id;
    });
    for (const Agent* candidate : waiting) {
        const bool taken = std::any_of(agents.begin(), agents.end(), [&](const Agent& other) {
            return other.intent && memory_[other.uav->id].grantSeconds > 0.0 &&
                   other.uav->position.distanceTo(candidate->uav->position) <= yieldRange;
        });
        if (taken) continue;
        Memory& memory = memory_[candidate->uav->id];
        memory.grantSeconds = grantDuration;
        memory.grantRemaining = remainingRoute(*candidate->uav);
    }
    for (auto& agent : agents) {
        if (!agent.intent) continue;
        const Memory& memory = memory_[agent.uav->id];
        // Right of way first, then the one closest to finishing, then lowest id.
        agent.priority = (agent.intent->holding ? -1.0e9 : 0.0) +
            (memory.grantSeconds > 0.0 ? 1.0e6 : 0.0) - remainingRoute(*agent.uav);
    }
    std::vector<Agent*> order;
    for (auto& agent : agents)
        if (agent.intent) order.push_back(&agent);
    std::sort(order.begin(), order.end(), [](const Agent* a, const Agent* b) {
        return a->priority != b->priority ? a->priority > b->priority : a->uav->id < b->uav->id;
    });

    std::vector<SteeringCommand> commands;
    for (std::size_t rank = 0; rank < order.size(); ++rank) {
        Agent& self = *order[rank];
        const UAVSnapshot& uav = *self.uav;
        const SteeringIntent& intent = *self.intent;
        Memory& memory = memory_[uav.id];
        const MotionLimits limits = limitsOf(uav.id);
        Vec2 preferred = limitSpeed(intent.preferredVelocity, uav.maxSpeed);

        // Persistently blocked: plan a temporary way around standing traffic.
        // Mission target and Core route are left untouched.
        const bool granted = memory.grantSeconds > 0.0;
        bool detouring = false;
        // A standing aircraft on the next corner can never be flown through.
        const bool cornerTaken = uav.plannedPath.size() > 1 &&
            std::any_of(agents.begin(), agents.end(), [&](const Agent& other) {
                return other.uav->id != uav.id && other.uav->velocity.length() <= 2.0 &&
                       (!other.intent || other.intent->holding) &&
                       other.uav->position.distanceTo(uav.plannedPath.front()) < guard;
            });
        // Rejoining after avoidance can leave a wall between us and the route.
        const bool wallBlocked = !uav.plannedPath.empty() && uav.velocity.length() < 5.0 &&
            legalPoint(world, uav.position) &&
            !legalSegment(world, uav.position, uav.plannedPath.front());
        if (!intent.holding && !uav.plannedPath.empty() &&
            (granted || cornerTaken || wallBlocked || memory.stalledSeconds > grantAfter)) {
            std::vector<Vec2> parked;
            for (const Agent& other : agents) {
                if (other.uav->id == uav.id || other.uav->velocity.length() > 2.0) continue;
                // Aircraft that will yield to us are not fixed obstacles.
                const bool fixed = !other.intent || other.intent->holding;
                if (!granted || fixed) parked.push_back(other.uav->position);
            }
            Vec2 goal = uav.plannedPath.front();
            if (uav.plannedPath.size() > 1 && !clearOf(goal, goal, parked, guard)) {
                // The corner itself is occupied: rejoin on the following leg.
                const Vec2 leg = uav.plannedPath[1] - goal;
                const double length = leg.length();
                for (double d = detourCell; d < length; d += detourCell) {
                    const Vec2 candidate = goal + leg * (d / length);
                    if (!clearOf(candidate, candidate, parked, guard + 3.0)) continue;
                    Vec2 across{-leg.y / length, leg.x / length};
                    if (dot(across, candidate - uav.position) < 0.0) across = across * -1.0;
                    goal = legalPoint(world, candidate + across * detourCell)
                               ? candidate + across * detourCell : candidate;
                    break;
                }
            }
            if (wallBlocked || (!parked.empty() && (goal.distanceTo(uav.plannedPath.front()) > 1.0 ||
                                    !clearOf(uav.position, goal, parked, guard)))) {
                const Vec2 next = detourPoint(world, uav.position, goal, parked, guard + 1.5);
                if (next.distanceTo(uav.position) > 1.0) {
                    preferred = (next - uav.position).normalized() *
                                std::min(uav.maxSpeed,
                                         std::max(8.0, 2.0 * next.distanceTo(uav.position)));
                    detouring = true;
                }
            }
        }
        // A corner right next to a standing aircraft leaves no room for a fast
        // turn: creep onto it so Core can register the waypoint.
        bool creeping = false;
        if (!intent.holding && !detouring && !uav.plannedPath.empty() &&
            uav.position.distanceTo(uav.plannedPath.front()) < 30.0) {
            const Vec2 corner = uav.plannedPath.front();
            for (const Agent& other : agents) {
                if (other.uav->id != uav.id && other.uav->velocity.length() <= 2.0 &&
                    other.uav->position.distanceTo(corner) < comfort &&
                    (uav.plannedPath.size() == 1 ||
                     other.uav->position.distanceTo(corner) >= guard)) {
                    creeping = true;
                    preferred = limitSpeed(preferred, 6.0);
                }
            }
        }
        // A blocked aircraft may use the space down to the hard limit; the
        // hard check below still guarantees the separation.
        const double room = granted || detouring || creeping || memory.stalledSeconds > grantAfter
            ? config_.safeDistance + 3.0 : comfort;
        // Give way to a neighbour that holds the right of way.
        const Agent* rightOfWay = nullptr;
        if (!granted) {
            for (const Agent& other : agents) {
                if (other.intent && other.uav->id != uav.id && !other.uav->plannedPath.empty() &&
                    memory_[other.uav->id].grantSeconds > 0.0 &&
                    other.uav->position.distanceTo(uav.position) <= yieldRange &&
                    (!rightOfWay || other.uav->position.distanceTo(uav.position) <
                                        rightOfWay->uav->position.distanceTo(uav.position)))
                    rightOfWay = &other;
            }
        }
        const Vec2 forward = preferred.length() > epsilon ? preferred.normalized()
                                                          : heading(uav.headingRad);
        bool routeAligned = false;
        if (!uav.plannedPath.empty() && preferred.length() > epsilon) {
            const Vec2 offset = uav.plannedPath.front() - uav.position;
            routeAligned = offset.length() > epsilon &&
                dot(offset.normalized(), forward) > 1.0 - 1e-12;
        }

        struct Score {
            bool safe = true;
            double clearance = std::numeric_limits<double>::infinity();
            double value = 0.0;
            double nearest = std::numeric_limits<double>::infinity();
            Trail trail;
        };
        // Never steer to a spot from which Core can no longer fly the route.
        const bool routeVisible = !uav.plannedPath.empty() &&
            legalSegment(world, uav.position, uav.plannedPath.front());
        const double clearance = legalPoint(world, uav.position, wallClearance) ? wallClearance : 0.0;
        const auto evaluate = [&](const Action& action) {
            Score score;
            for (const Motion& after : outcomes(uav, action, limits, dt)) {
                Trail trail = brakingTrail(uav.position, after, limits.acceleration, times);
                for (const Agent& other : agents) {
                    if (other.uav->id == uav.id) continue;
                    const double distance = closest(trail, other.committed);
                    score.clearance = std::min(score.clearance, distance);
                    // At the limit, holding or turning on the spot stays legal;
                    // only getting any closer is rejected.
                    const double now = uav.position.distanceTo(other.uav->position);
                    // The 1e-3 slack lets a UAV rotate on the spot there.
                    const double limit = std::max(std::min(guard, now) - 1e-3,
                                                  std::min(now - 1e-4, config_.safeDistance + 0.05));
                    if (distance < limit - 1e-9) score.safe = false;
                }
                // A clear route is Core's job; steering must not leave the map.
                if (!action.alongRoute && after.speed > 1e-2 &&
                    !(legalPoint(world, after.position, clearance) &&
                      legalPoint(world, trail.back(), clearance)))
                    score.safe = false;
                if (!action.alongRoute && routeVisible && after.speed > 1e-2 &&
                    !legalSegment(world, trail.back(), uav.plannedPath.front()))
                    score.safe = false;
                if (score.trail.empty()) score.trail = std::move(trail);
            }

            // Soft forecast over the look-ahead window.
            Motion motion = motionOf(uav);
            Vec2 course = action.velocity;
            if (action.pivotTo.length() > epsilon) {
                motion.angle = std::atan2(action.pivotTo.y, action.pivotTo.x);
                course = action.pivotTo;
            }
            Trail ahead{motion.position};
            for (std::size_t i = 1; i < aheadTimes.size(); ++i) {
                motion = steer(motion, course, uav.maxSpeed, limits,
                               aheadTimes[i] - aheadTimes[i - 1]);
                // The UAV brakes at its waypoint; do not forecast beyond it.
                if (!uav.plannedPath.empty() && !detouring && !intent.alwaysCommand) {
                    const Vec2 leg = uav.plannedPath.front() - uav.position;
                    if (leg.length() > epsilon && dot(course.normalized(), leg.normalized()) > 0.99 &&
                        dot(motion.position - uav.position, leg.normalized()) >= leg.length()) {
                        motion.position = uav.plannedPath.front();
                        motion.speed = 0.0;
                        course = {};
                    }
                }
                ahead.push_back(motion.position);
            }
            double conflict = 0.0;
            double blocking = 0.0;
            for (std::size_t index = 0; index < agents.size(); ++index) {
                const Agent& other = agents[index];
                if (other.uav->id == uav.id ||
                    uav.position.distanceTo(other.uav->position) > interactionRange) continue;
                double nearest = std::numeric_limits<double>::infinity();
                double when = 0.0;
                for (std::size_t i = 0; i < ahead.size(); ++i) {
                    const Vec2 position = other.uav->position + other.velocity * aheadTimes[i];
                    const double distance = ahead[i].distanceTo(position);
                    if (distance < nearest) { nearest = distance; when = aheadTimes[i]; }
                }
                score.nearest = std::min(score.nearest, nearest);
                // Already inside the limit: every option has the same nearest
                // distance, so reward the ones that end up farther away.
                const double now = uav.position.distanceTo(other.uav->position);
                if (now < guard)
                    conflict -= (ahead.back().distanceTo(other.uav->position) - now) / comfortMargin;
                if (nearest < room)
                    conflict += (room - nearest) / comfortMargin / (0.5 + when);
                // Clear the path of higher-priority traffic.
                const bool higher = std::find(order.begin(), order.begin() + rank, &other) !=
                                    order.begin() + rank;
                if (higher) {
                    const Vec2 ray = other.intent->preferredVelocity * config_.lookAheadSeconds;
                    const Vec2 mine = ahead[ahead.size() / 3];
                    const double squared = dot(ray, ray);
                    if (squared > epsilon) {
                        const double t = std::clamp(dot(mine - other.uav->position, ray) / squared,
                                                    0.0, 1.0);
                        const double gap = mine.distanceTo(other.uav->position + ray * t);
                        blocking += std::max(0.0, comfort - gap) / comfort;
                    }
                }
            }
            const double speed = std::max(1.0, uav.maxSpeed);
            const Vec2 intended = action.pivotTo.length() > epsilon ? action.pivotTo
                                                                  : action.velocity;
            double progress = dot(intended, forward) / speed;
            if (!uav.plannedPath.empty() && !detouring && !intent.alwaysCommand) {
                const Vec2 goal = uav.plannedPath.front();
                const Vec2 at = ahead[std::min<std::size_t>(5, ahead.size() - 1)];
                progress = (uav.position.distanceTo(goal) - at.distanceTo(goal)) / speed;
            }
            if (intent.paced) {
                const double pace = preferred.length() / speed;
                progress = std::min(progress, pace) -
                           std::max(0.0, intended.length() / speed - pace);
            }
            double keepClear = 0.0;
            if (rightOfWay) {
                const Vec2 from = rightOfWay->uav->position;
                const Vec2 corner = rightOfWay->uav->plannedPath.front();
                const Vec2 reach = corner.distanceTo(from) < comfort && corner.distanceTo(from) > epsilon
                    ? from + (corner - from).normalized() * comfort : corner;
                const Vec2 mine = ahead[std::min<std::size_t>(7, ahead.size() - 1)];
                keepClear = std::max(0.0, comfort + 8.0 - segmentDistance(mine, from, reach)) / 4.0;
                progress *= 0.25;
            }
            score.value = -keepClear + (intent.holding
                              ? -dot(action.velocity, action.velocity) / (speed * speed)
                              : 4.0 * progress) -
                          6.0 * conflict - 3.0 * blocking + action.preference;
            // Among equally safe options prefer the one with less radar time.
            if (radarCost(world, uav.position) <= 0.0) {
                double exposure = 0.0;
                for (std::size_t i = 1; i <= ahead.size() / 2; ++i)
                    exposure += radarCost(world, ahead[i]);
                score.value -= std::min(3.0, 0.1 * exposure);
            }
            if (memory.side != 0 && action.side == memory.side) score.value += 0.6;
            if (memory.side != 0 && action.side == -memory.side && memory.holdSeconds > 0.0)
                score.value -= 1.5;
            return score;
        };

        // Without a command Core follows its own validated route, even when the
        // current heading is not yet aligned with the next waypoint.
        const Action wanted{preferred, intent.alwaysCommand || intent.holding || detouring || creeping,
                            detouring,
                            !uav.plannedPath.empty() && !intent.holding && !detouring &&
                                (routeAligned || !(intent.alwaysCommand || intent.holding)),
                            0, 0.3};
        Action best = wanted;
        Score bestScore = evaluate(wanted);
        const bool undisturbed = bestScore.safe && !rightOfWay &&
                                 (detouring || creeping || bestScore.nearest >= comfort);

        if (!undisturbed) {
            std::vector<Action> options;
            const double cruise = uav.maxSpeed;
            if (routeAligned) {
                options.push_back({forward * (preferred.length() * 0.6), true, false, true, 0, 0.0});
                options.push_back({forward * (preferred.length() * 0.3), true, false, true, 0, 0.0});
            }
            options.push_back({{}, true, !intent.holding, false, 0, 0.0});
            const Vec2 blended = limitSpeed(preferred + intent.adjustment, uav.maxSpeed);
            options.push_back({blended, true, true, false, 0, 0.0});
            // A positive angle is the same turning side for everyone, which
            // breaks head-on symmetry deterministically.
            for (const double degrees : {30.0, 60.0, 90.0, 135.0, 180.0}) {
                for (const int side : {1, -1}) {
                    if (degrees == 180.0 && side < 0) continue;
                    const Vec2 direction = rotate(forward, side * degrees * pi / 180.0);
                    double preference = side > 0 ? 0.15 : 0.0;
                    for (const double scale : {1.0, 0.5, 0.2})
                        options.push_back({direction * (cruise * scale), true, true, false,
                                           degrees == 180.0 ? 0 : side, preference});
                }
            }
            if (uav.velocity.length() < 1.0) {
                for (const double degrees : {0.0, 45.0, 90.0, 135.0, 180.0}) {
                    for (const int side : {1, -1}) {
                        if ((degrees == 180.0 || degrees == 0.0) && side < 0) continue;
                        const Vec2 direction = rotate(forward, side * degrees * pi / 180.0);
                        if (dot(direction, heading(uav.headingRad)) > 0.99) continue;
                        options.push_back({direction * 1e-4, true, true, false,
                                           degrees == 180.0 || degrees == 0.0 ? 0 : side, -0.3,
                                           direction * cruise});
                    }
                }
            }
            for (const Action& option : options) {
                Score score = evaluate(option);
                const bool better = score.safe != bestScore.safe ? score.safe :
                    score.safe ? score.value > bestScore.value : score.clearance > bestScore.clearance;
                if (better) {
                    best = option;
                    bestScore = std::move(score);
                }
            }
        }

        self.committed = bestScore.trail;
        self.velocity = best.pivotTo.length() > epsilon ? Vec2{} : best.velocity;
        if (best.side != 0) {
            if (memory.side != best.side) memory.holdSeconds = 1.0;
            memory.side = best.side;
        }
        memory.holdSeconds = std::max(0.0, memory.holdSeconds - dt);
        if (undisturbed) memory.side = 0;
        if (best.command) commands.push_back({uav.id, best.velocity, best.avoidance});
    }
    return commands;
}
