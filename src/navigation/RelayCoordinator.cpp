#include "navigation/RelayCoordinator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

RelayCoordinator::RelayCoordinator(double minBatteryPct) : minBatteryPct_(minBatteryPct) {
    if (!std::isfinite(minBatteryPct_) || minBatteryPct_ < 20.0 || minBatteryPct_ >= 100.0) {
        throw std::invalid_argument("Invalid minimum relay battery");
    }
}

bool RelayCoordinator::isValidTarget(const WorldSnapshot& world, Vec2 position) {
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        position.x < 0.0 || position.y < 0.0 ||
        position.x >= world.map.width || position.y >= world.map.height) {
        return false;
    }

    const auto blocked = [position](const ZoneSpec& zone) {
        if (zone.shape == ZoneShape::Circle) {
            return position.distanceTo(zone.position) <= zone.radius;
        }

        if (zone.shape == ZoneShape::Rectangle) {
            return position.x >= zone.position.x &&
                   position.x <= zone.position.x + zone.width &&
                   position.y >= zone.position.y &&
                   position.y <= zone.position.y + zone.height;
        }

        return true;
    };

    return std::none_of(world.obstacles.begin(), world.obstacles.end(), blocked) &&
           std::none_of(world.noFlyZones.begin(), world.noFlyZones.end(), blocked);
}

namespace {
// Cancel only when the link survives without the relay with this much to spare,
// so a target hovering at the range edge does not cause a stream of new orders.
constexpr double releaseRangeFactor = 0.9;

struct Placement {
    double travel = std::numeric_limits<double>::infinity();
    Vec2 position;
};

// Nearest legal hover point from which `relay` would reconnect `target`.
Placement placeRelay(const WorldSnapshot& world, const std::vector<CommStatusUpdate>& current,
                     std::size_t i, std::size_t j) {
    CommNetworkGraph network;
    const std::size_t count = world.uavs.size();
    const auto& target = world.uavs[i];
    const auto& relay = world.uavs[j];
    Placement best;
    for (std::size_t k = 0; k <= count; ++k) {
        if (k == i || k == j) {
            continue;
        }

        Vec2 anchor;
        double anchorRange = 0.0;

        if (k == count) {
            anchor = world.base.position;
            anchorRange = world.base.commRange;
        } else {
            const auto& upstream = world.uavs[k];

            if (upstream.type != UAVType::Relay ||
                current[k].status == CommStatus::Disconnected) {
                continue;
            }

            anchor = upstream.position;
            anchorRange = upstream.commRange;
        }

        const double firstRange = std::min(anchorRange, relay.commRange);
        const double secondRange = std::min(relay.commRange, target.commRange);

        if (firstRange <= 0.0 || secondRange <= 0.0) {
            continue;
        }

        const Vec2 direction = target.position - anchor;
        const double distance = direction.length();

        if (distance < 1e-9 || !std::isfinite(distance)) {
            continue;
        }

        const double lower = std::max(0.0, 1.0 - secondRange / distance);
        const double upper = std::min(1.0, firstRange / distance);

        if (lower > upper) {
            continue;
        }

        const Vec2 relative = relay.position - anchor;
        const double projection = (relative.x * direction.x + relative.y * direction.y) / (distance * distance);
        const double nearest = std::clamp(projection, lower, upper);
        const double middle = (lower + upper) * 0.5;

        const std::array<double, 5> samples{
            nearest, middle, lower, upper, lower + (upper - lower) * 0.1
        };

        for (double t : samples) {
            const Vec2 position = anchor + direction * t;

            if (!RelayCoordinator::isValidTarget(world, position)) {
                continue;
            }

            WorldSnapshot predicted = world;
            predicted.uavs[j].position = position;

            const auto updated = network.analyzeConnections(predicted);

            if (updated[i].status == CommStatus::Disconnected) {
                continue;
            }

            bool preserved = true;

            for (std::size_t n = 0; n < count; ++n) {
                if (current[n].status != CommStatus::Disconnected &&
                    updated[n].status == CommStatus::Disconnected) {
                    preserved = false;
                    break;
                }
            }

            if (!preserved) {
                continue;
            }

            const double travelDistance = relay.position.distanceTo(position);

            if (travelDistance < best.travel) {
                best = {travelDistance, position};
            }
        }
    }

    return best;
}

bool canServe(const UAVSnapshot& relay, double minBatteryPct) {
    return std::isfinite(relay.batteryPct) && relay.batteryPct > minBatteryPct &&
           std::isfinite(relay.maxSpeed) && relay.maxSpeed > 0.0 &&
           relay.flightMode != FlightMode::ReturningHome &&
           relay.flightMode != FlightMode::Emergency;
}
} // namespace

std::vector<RelayAssignment> RelayCoordinator::assignTargets(const WorldSnapshot& world) const {
    CommNetworkGraph network;
    const auto current = network.analyzeConnections(world);

    const std::size_t count = world.uavs.size();
    std::vector<RelayAssignment> orders;

    // Re-evaluate running assignments: release, move, or leave alone.
    for (std::size_t j = 0; j < count; ++j) {
        const auto& relay = world.uavs[j];
        if (relay.type != UAVType::Relay || !relay.relayAssignedUavId.has_value() ||
            relay.flightMode == FlightMode::ReturningHome ||
            relay.flightMode == FlightMode::Emergency) {
            continue;
        }
        const RelayAssignment cancel{relay.id, std::nullopt, std::nullopt};
        std::size_t i = 0;
        while (i < count && world.uavs[i].id != *relay.relayAssignedUavId) {
            ++i;
        }
        if (i == count) {
            orders.push_back(cancel);
            continue;
        }

        // Would anyone lose the link if this relay stopped serving?
        // A finished target stays where it is, so its link cannot flicker.
        const double margin = world.uavs[i].flightMode == FlightMode::Completed
            ? 1.0 : releaseRangeFactor;
        WorldSnapshot without = world;
        for (auto& uav : without.uavs) {
            uav.commRange *= margin;
        }
        without.base.commRange *= margin;
        without.uavs[j].commRange = 0.0;
        const auto released = network.analyzeConnections(without);
        bool needed = released[i].status == CommStatus::Disconnected;
        for (std::size_t n = 0; n < count; ++n) {
            if (n != j && current[n].status != CommStatus::Disconnected &&
                released[n].status == CommStatus::Disconnected) {
                needed = true;
            }
        }
        if (!needed) {
            orders.push_back(cancel);
            continue;
        }

        // The ordered destination still works: do not issue new orders.
        WorldSnapshot arrived = world;
        arrived.uavs[j].position = relay.target;
        if (canServe(relay, minBatteryPct_) &&
            network.analyzeConnections(arrived)[i].status != CommStatus::Disconnected) {
            continue;
        }

        const Placement next = canServe(relay, minBatteryPct_)
            ? placeRelay(world, current, i, j) : Placement{};
        if (std::isfinite(next.travel)) {
            orders.push_back({relay.id, world.uavs[i].id, next.position});
        } else if (current[i].status == CommStatus::Disconnected) {
            orders.push_back(cancel);   // no legal position can help any more
        }
    }

    double bestDistance = std::numeric_limits<double>::infinity();
    std::optional<RelayAssignment> best;

    for (std::size_t i = 0; i < count; ++i) {
        const auto& target = world.uavs[i];

        if (current[i].status != CommStatus::Disconnected || target.commRange <= 0.0) {
            continue;
        }

        const bool alreadyAssigned = std::any_of(world.uavs.begin(), world.uavs.end(),
            [&target](const UAVSnapshot& uav) {
                return uav.type == UAVType::Relay && uav.relayAssignedUavId == target.id;
            });
        if (alreadyAssigned) {
            continue;
        }

        for (std::size_t j = 0; j < count; ++j) {
            const auto& relay = world.uavs[j];

            if (i == j || relay.type != UAVType::Relay ||
                current[j].status == CommStatus::Disconnected ||
                relay.relayAssignedUavId.has_value() || !canServe(relay, minBatteryPct_)) {
                continue;
            }

            const Placement placement = placeRelay(world, current, i, j);
            if (placement.travel < bestDistance) {
                bestDistance = placement.travel;
                best = RelayAssignment{relay.id, target.id, placement.position};
            }
        }
    }

    if (best.has_value()) {
        orders.push_back(*best);
    }

    return orders;
}

RelayReport RelayCoordinator::report(const WorldSnapshot& world) const {
    constexpr double arrivalTolerance = 1.0;
    CommNetworkGraph network;
    const auto current = network.analyzeConnections(world);
    const std::size_t count = world.uavs.size();
    RelayReport result;

    for (std::size_t j = 0; j < count; ++j) {
        const auto& relay = world.uavs[j];
        if (relay.type != UAVType::Relay) {
            continue;
        }
        RelayRole role;
        role.relayUavId = relay.id;
        role.assignedUavId = relay.relayAssignedUavId;
        if (role.assignedUavId) {
            // While assigned, Core's target is the hover point, so Completed
            // here would describe the role and never the relay's own mission.
            role.roleArrived = relay.position.distanceTo(relay.target) <= arrivalTolerance;
            WorldSnapshot without = world;
            without.uavs[j].commRange = 0.0;
            const auto removed = network.analyzeConnections(without);
            for (std::size_t i = 0; i < count; ++i) {
                if (world.uavs[i].id == *role.assignedUavId) {
                    role.providingService =
                        current[i].status != CommStatus::Disconnected &&
                        removed[i].status == CommStatus::Disconnected;
                }
            }
        } else {
            role.missionCompleted = relay.flightMode == FlightMode::Completed;
        }
        result.relays.push_back(role);
    }

    for (std::size_t i = 0; i < count; ++i) {
        const auto& target = world.uavs[i];
        if (current[i].status != CommStatus::Disconnected) {
            continue;
        }
        bool anyRelay = false;
        bool anyFree = false;
        bool anyPlace = false;
        const UAVSnapshot* assigned = nullptr;
        for (std::size_t j = 0; j < count; ++j) {
            const auto& relay = world.uavs[j];
            if (i == j || relay.type != UAVType::Relay) {
                continue;
            }
            anyRelay = true;
            if (relay.relayAssignedUavId == target.id) {
                assigned = &relay;
            }
            if (current[j].status != CommStatus::Disconnected &&
                !relay.relayAssignedUavId && canServe(relay, minBatteryPct_)) {
                anyFree = true;
                anyPlace = anyPlace ||
                    std::isfinite(placeRelay(world, current, i, j).travel);
            }
        }
        std::string reason;
        if (assigned) {
            reason = assigned->position.distanceTo(assigned->target) <= arrivalTolerance
                ? "Assigned relay arrived but the link is still out of range"
                : "Assigned relay is still on its way";
        } else if (!anyRelay) {
            reason = "No relay aircraft";
        } else if (!anyFree) {
            reason = "No free relay with a link and enough battery";
        } else if (!anyPlace) {
            reason = "No legal relay position within range";
        } else {
            reason = "Waiting for relay assignment";
        }
        result.unserved.push_back({target.id, reason});
    }
    return result;
}
