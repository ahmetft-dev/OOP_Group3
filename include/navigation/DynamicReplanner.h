#ifndef DYNAMIC_REPLANNER_H
#define DYNAMIC_REPLANNER_H

#include "navigation/AStarSolver.h"
#include "navigation/NavigationTypes.h"
#include "io/Scenario.h"

#include <memory>

class DynamicReplanner {
public:
    explicit DynamicReplanner(const Scenario& scenario);

    PathResult planPath(Vec2 start, Vec2 goal) const;
    bool onMapChanged(const MapChange& change);
    int mapRevision() const noexcept;

private:
    Scenario scenario_;
    std::unique_ptr<GridMap> grid_;
    std::unique_ptr<AStarSolver> solver_;
    int mapRevision_ = 0;
};

#endif
