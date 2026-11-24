#ifndef NAVIGATION_TYPES_H
#define NAVIGATION_TYPES_H

#include "core/Types.h"
#include <optional>

// ==================== PATH RESULT ====================

struct PathResult {
    bool success = false;

    std::vector<Vec2> waypoints;

    std::string reason;
};

// ==================== STEERING COMMAND ====================

struct SteeringCommand {
    int uavId = 0;

    Vec2 desiredVelocity;

    bool avoidanceActive = false;
};

// ==================== COMMUNICATION UPDATE ====================

struct CommStatusUpdate {
    int uavId = 0;

    CommStatus status = CommStatus::Disconnected;
};

// ==================== RELAY ASSIGNMENT ====================

struct RelayAssignment {
    int relayUavId = 0;

    std::optional<int> assignedUavId;

    std::optional<Vec2> target;
};

// ==================== MAP CHANGE ====================

struct MapChange {
    int mapRevision = 0;

    std::vector<ThreatZone> threats;
    std::vector<ZoneSpec> obstacles;
    std::vector<ZoneSpec> noFlyZones;
};

#endif