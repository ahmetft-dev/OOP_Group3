#ifndef NAVIGATION_ZONE_GEOMETRY_H
#define NAVIGATION_ZONE_GEOMETRY_H

#include "core/Types.h"

#include <algorithm>
#include <cmath>
#include <utility>

// Exact segment/zone test, closed like Core's movement check: touching the
// boundary counts as a hit.
inline bool segmentHitsZone(Vec2 start, Vec2 end, const ZoneSpec& zone) {
    const Vec2 delta = end - start;

    if (zone.shape == ZoneShape::Circle) {
        const double squared = delta.x * delta.x + delta.y * delta.y;

        if (squared <= 1e-12) {
            return start.distanceTo(zone.position) <= zone.radius;
        }

        const Vec2 offset = zone.position - start;
        const double projection = (offset.x * delta.x + offset.y * delta.y) / squared;
        const double t = std::clamp(projection, 0.0, 1.0);
        const Vec2 closest = start + delta * t;

        return closest.distanceTo(zone.position) <= zone.radius;
    }

    if (zone.shape == ZoneShape::Rectangle) {
        double enter = 0.0;
        double leave = 1.0;

        const auto overlapsAxis = [&enter, &leave](double p, double d, double low, double high) {
            if (std::abs(d) < 1e-12) {
                return p >= low && p <= high;
            }

            double first = (low - p) / d;
            double second = (high - p) / d;

            if (first > second) {
                std::swap(first, second);
            }

            enter = std::max(enter, first);
            leave = std::min(leave, second);
            return enter <= leave;
        };

        return overlapsAxis(start.x, delta.x, zone.position.x, zone.position.x + zone.width) &&
               overlapsAxis(start.y, delta.y, zone.position.y, zone.position.y + zone.height);
    }

    return true;
}

#endif
