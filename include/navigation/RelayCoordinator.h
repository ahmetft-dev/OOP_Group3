#ifndef RELAY_COORDINATOR_H
#define RELAY_COORDINATOR_H

#include "navigation/CommNetworkGraph.h"

#include <optional>
#include <string>
#include <vector>

// Three separate facts about a relay aircraft; none implies another.
struct RelayRole {
    int relayUavId = 0;
    std::optional<int> assignedUavId;
    bool roleArrived = false;       // holding the ordered hover point
    bool providingService = false;  // the assigned UAV is linked only thanks to it
    bool missionCompleted = false;  // its own scenario mission, not the role
};

struct UnservedUav {
    int uavId = 0;
    std::string reason;
};

struct RelayReport {
    std::vector<RelayRole> relays;
    std::vector<UnservedUav> unserved;  // every UAV currently without a link
};

class RelayCoordinator {
public:
    // A hover point must be on the map and outside obstacles and no-fly zones.
    static bool isValidTarget(const WorldSnapshot& world, Vec2 position);

    explicit RelayCoordinator(double minBatteryPct = 25.0);

    std::vector<RelayAssignment> assignTargets(const WorldSnapshot& world) const;
    // Read-only view computed from the snapshot; keeps no history.
    RelayReport report(const WorldSnapshot& world) const;

private:
    double minBatteryPct_;

};

#endif
