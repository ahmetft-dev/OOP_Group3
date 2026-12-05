#include "navigation/FormationController.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

FormationController::FormationController(double spacing) : spacing_(spacing) {
    if (!std::isfinite(spacing_) || spacing_ <= 0.0) {
        throw std::invalid_argument("Formation spacing must be positive and finite");
    }  
}

std::vector<FormationTarget> FormationController::calculateTargets(const WorldSnapshot& world, int leaderId, FormationType formation) const {
    if (formation == FormationType::None || world.uavs.empty()) {
        return {};
    }

    std::vector<const UAVSnapshot*> members;
    members.reserve(world.uavs.size());

    for (const auto& uav : world.uavs) {
        members.push_back(&uav);
    }

    std::sort(members.begin(), members.end(), [](const UAVSnapshot* a, const UAVSnapshot* b){
        return a->id < b->id;
    }); 

    for (std::size_t i = 1; i < members.size(); ++i) {
        if (members[i - 1]->id == members[i]->id) {
            throw std::invalid_argument("Duplicate UAV ID");
        }
    }

    const auto leaderIt = std::find_if(members.begin(), members.end(), [leaderId](const UAVSnapshot* uav) {
        return uav->id == leaderId;
    });
    
    if (leaderIt == members.end()) {
        throw std::invalid_argument("Leader UAV not found");
    }

    const UAVSnapshot& leader = **leaderIt;

    if (!std::isfinite(leader.position.x) ||
        !std::isfinite(leader.position.y) ||
        !std::isfinite(leader.headingRad)) {
            throw std::invalid_argument("Invalid leader position or heading");
    }
    
    members.erase(leaderIt);
    members.insert(members.begin(), &leader);

    const Vec2 forward {
        std::cos(leader.headingRad),
        std::sin(leader.headingRad)
    };

    const Vec2 right {-forward.y, forward.x};

    std::vector<FormationTarget> targets;
    targets.reserve(members.size());

    if ( formation == FormationType::V) {
        targets.push_back({leader.id, leader.position});

        for (std::size_t i = 1; i < members.size(); ++i) {
            const double rank = static_cast<double>((i+1) / 2);
            const double side = i % 2 == 1? 1.0 : -1.0;

            const Vec2 offset = forward * (-rank * spacing_) + right * (side * rank * spacing_);
            targets.push_back({members[i]->id, leader.position + offset});
        }
        return targets;
    }

    if (formation == FormationType::Circle) {
        if (members.size() == 1) {
            return {{ leader.id, leader.position}};
        }

        const double pi = std::acos(-1.0);
        const double count = static_cast<double>(members.size());
        const double radius = spacing_ / ( 2.0* std::sin(pi / count));

        const Vec2 center = leader.position - forward * radius;

        for (std::size_t i = 0; i < members.size(); ++i) {
            const double angle = 2.0 * pi * static_cast<double>(i) / count;
            const Vec2 offset = forward * (radius * std::cos(angle)) + right * (radius * std::sin(angle));
            targets.push_back({members[i]->id, center + offset});
        }
        return targets;
    }

    throw std::invalid_argument("Unknown formation type");
} 