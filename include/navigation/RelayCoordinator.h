#ifndef RELAY_COORDINATOR_H
#define RELAY_COORDINATOR_H

#include "navigation/CommNetworkGraph.h"

class RelayCoordinator {
public:
    explicit RelayCoordinator(double minBatteryPct = 25.0);

    std::vector<RelayAssignment> assignTargets(const WorldSnapshot& world) const;

private:
    double minBatteryPct_;

    static bool isValidTarget(const WorldSnapshot& world, Vec2 position);
};

#endif
