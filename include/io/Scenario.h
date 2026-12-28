#ifndef SCENARIO_H
#define SCENARIO_H

#include "core/Types.h"
#include <optional>
#include <string>
#include <vector>

enum class MissionTriggerAxis {
    X,
    Y
};

struct MissionTrigger {
    int uavId = 0;
    MissionTriggerAxis axis = MissionTriggerAxis::X;
    double atLeast = 0.0;
};

struct MissionTargetUpdate {
    int uavId = 0;
    Vec2 target;
};

struct MissionEvent {
    std::string id;
    MissionTrigger when;
    std::vector<MissionTargetUpdate> targets;
};

struct UAVSpec {
    int id = 0;

    UAVType type = UAVType::Recon;

    Vec2 position;

    double maxSpeed = 0.0;
    double batteryPct = 100.0;
    double commRange = 0.0;

    Vec2 target;
    double maxTurnRateRadPerSec = 3.14159265358979323846;
    double maxAcceleration = 60.0;
    double payloadWeightKg = 0.0;
    std::vector<Vec2> patrolWaypoints;
    double sensorDuty = 0.0;
};

struct Scenario {
    int version = 1;

    std::optional<unsigned int> seed;

    MapSpec map;
    BaseSpec base;

    std::vector<UAVSpec> uavs;

    std::vector<ZoneSpec> obstacles;
    std::vector<ThreatZone> radarZones;
    std::vector<ZoneSpec> noFlyZones;

    FormationType formation = FormationType::None;
    std::vector<MissionEvent> missionEvents;
};

#endif