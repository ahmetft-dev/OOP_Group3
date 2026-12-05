#ifndef ASTAR_SOLVER_H
#define ASTAR_SOLVER_H

#include "navigation/GridMap.h"
#include "navigation/PathFinder.h"

#include <vector>

class AStarSolver final : public Pathfinder {
public:
    AStarSolver(const GridMap& grid, std::vector<ThreatZone> threats = {});

    PathResult findPath(Vec2 start, Vec2 goal) const override;

private:
    const GridMap& grid_;
    std::vector<ThreatZone> threats_;

    double stepCost(GridMap::Cell from, GridMap::Cell to) const;
};

#endif
