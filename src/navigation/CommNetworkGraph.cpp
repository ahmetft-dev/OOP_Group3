#include "navigation/CommNetworkGraph.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <queue>
#include <stdexcept>
#include <unordered_set>
#include <vector>

bool CommNetworkGraph::canLink(Vec2 a, double rangeA, Vec2 b, double rangeB) {
    if ( rangeA <= 0.0 || rangeB <= 0.0) {
        return false;
    }

    return a.distanceTo(b) <= std::min(rangeA, rangeB);
}

std::vector<CommStatusUpdate> CommNetworkGraph::analyzeConnections(const WorldSnapshot& world) const {
    if (!std::isfinite(world.base.position.x) ||
        !std::isfinite(world.base.position.y) ||
        !std::isfinite(world.base.commRange) ||
        world.base.commRange < 0.0) {
            throw std::invalid_argument("Invalid base communication data");
    }

    std::unordered_set<int> ids;

    for (const auto& uav : world.uavs) {
        if (!ids.insert(uav.id).second) {
            throw std::invalid_argument("Duplicate UAV ID");
        }

        if (!std::isfinite(uav.position.x) || 
            !std::isfinite(uav.position.y) ||
            !std::isfinite(uav.commRange) || 
            uav.commRange < 0.0) {
                throw std::invalid_argument("Invalid UAV communication data");
        }
    }

    const std::size_t count = world.uavs.size();
    const std::size_t baseIndex = count;
    
    std::vector<std::vector<std::size_t>> links(count + 1);
    std::vector<bool> direct(count, false);

    for (std::size_t i = 0; i < count; ++i) {
        const auto& uav = world.uavs[i];

        if (canLink(world.base.position, world.base.commRange, uav.position, uav.commRange)) {
            links[baseIndex].push_back(i);
            links[i].push_back(baseIndex);
            direct[i] = true;
        }

        for (std::size_t j = i + 1; j < count; ++j) {
            const auto& other = world.uavs[j];

            if (canLink(uav.position, uav.commRange, other.position, other.commRange)) {
                links[i].push_back(j);
                links[j].push_back(i);
            }
        }
    }

    std::vector<bool> visited(count + 1, false);
    std::queue<std::size_t> pending;

    visited[baseIndex] = true;
    pending.push(baseIndex);

    while (!pending.empty()) {
        const std::size_t current = pending.front();
        pending.pop();

        if (current != baseIndex && world.uavs[current].type != UAVType::Relay) {
            continue;
        }

        for (std::size_t neighbor : links[current]) {
            if (!visited[neighbor]) {
                visited[neighbor] = true;
                pending.push(neighbor);
            }
        }
    }

    std::vector<CommStatusUpdate> result;
    result.reserve(count);

    for (std::size_t i = 0; i < count; ++i) {
        CommStatus status = CommStatus::Disconnected;

        if (visited[i]) {
            status = direct[i] ? CommStatus::Connected : CommStatus::Relayed;
        }

        result.push_back({world.uavs[i].id, status});
    }

    return result;

}