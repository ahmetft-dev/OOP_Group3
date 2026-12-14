#ifndef RECORDED_FRAME_H
#define RECORDED_FRAME_H

#include "core/Types.h"
#include <vector>

struct RecordedFrame
{
    double timestampSec = 0.0;
    int mapRevision = 0;

    std::vector<UAVSnapshot> uavs;
    std::vector<ThreatZone> threats;
    std::vector<ZoneSpec> noFlyZones;
};

#endif