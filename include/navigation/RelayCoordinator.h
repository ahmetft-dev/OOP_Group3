#ifndef RELAY_COORDINATOR_H
#define RELAY_COORDINATOR_H

#include "navigation/CommNetworkGraph.h"

class RelayCoordinator {
public:
    // A hover point must be on the map and outside obstacles and no-fly zones.
    static bool isValidTarget(const WorldSnapshot& world, Vec2 position);

    explicit RelayCoordinator(double minBatteryPct = 25.0);

    std::vector<RelayAssignment> assignTargets(const WorldSnapshot& world) const;

private:
    double minBatteryPct_;

};

#endif
