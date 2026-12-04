
#ifndef PATHFINDER_H
#define PATHFINDER_H

#include "navigation/NavigationTypes.h"

class Pathfinder {
public:
    virtual ~Pathfinder() = default;

    virtual PathResult findPath(Vec2 start, Vec2 goal) const = 0;
};

#endif
