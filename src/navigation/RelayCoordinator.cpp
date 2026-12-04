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

std::vector<RelayAssignment> RelayCoordinator::assignTargets(const WorldSnapshot& world) const {
    CommNetworkGraph network;
    const auto current = network.analyzeConnections(world);

    const std::size_t count = world.uavs.size();
    double bestDistance = std::numeric_limits<double>::infinity();
    std::optional<RelayAssignment> best;

    for (std::size_t i = 0; i < count; ++i) {
        const auto& target = world.uavs[i];

        if (current[i].status != CommStatus::Disconnected || target.commRange <= 0.0) {
            continue;
        }

        bool alreadyAssigned = false;

        for (const auto& uav : world.uavs) {
            if (uav.type == UAVType::Relay && uav.relayAssignedUavId == target.id) {
                alreadyAssigned = true;
                break;
            }
        }

        if (alreadyAssigned) {
            continue;
        }

        for (std::size_t j = 0; j < count; ++j) {
            const auto& relay = world.uavs[j];

            if (i == j || relay.type != UAVType::Relay ||
                current[j].status == CommStatus::Disconnected ||
                relay.relayAssignedUavId.has_value()) {
                continue;
            }

            if (!std::isfinite(relay.batteryPct) || relay.batteryPct <= minBatteryPct_ ||
                !std::isfinite(relay.maxSpeed) || relay.maxSpeed <= 0.0) {
                continue;
            }

            if (relay.flightMode == FlightMode::ReturningHome ||
                relay.flightMode == FlightMode::Emergency ||
                relay.flightMode == FlightMode::Completed) {
                continue;
            }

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

                    if (!isValidTarget(world, position)) {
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

                    if (travelDistance < bestDistance) {
                        bestDistance = travelDistance;
                        best = RelayAssignment{relay.id, target.id, position};
                    }
                }
            }
        }
    }

    if (best.has_value()) {
        return {*best};
    }

    return {};
}
