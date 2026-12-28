#ifndef RECORDED_FRAME_H
#define RECORDED_FRAME_H

#include "core/Types.h"
#include <string>
#include <vector>

struct RecordedFormationContext
{
    FormationType selectedFormation = FormationType::None;
    FormationType appliedFormation = FormationType::None;
    std::vector<int> activeMemberIds;
    std::string reason;
    bool hasContext = false;
};

struct RecordedFrame
{
    double timestampSec = 0.0;
    int mapRevision = 0;

    std::vector<UAVSnapshot> uavs;
    std::vector<ThreatZone> threats;
    std::vector<ZoneSpec> noFlyZones;
    std::vector<ZoneSpec> obstacles;

    FormationType selectedFormation = FormationType::None;
    RecordedFormationContext formation;
};

#endif