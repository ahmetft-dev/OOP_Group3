#ifndef DYNAMIC_REPLANNER_H
#define DYNAMIC_REPLANNER_H

#include "navigation/AStarSolver.h"
#include "navigation/NavigationTypes.h"
#include "io/Scenario.h"

#include <memory>
#include <vector>

class DynamicReplanner {
public:
    explicit DynamicReplanner(const Scenario& scenario);

    PathResult planPath(Vec2 start, Vec2 goal) const;
    // Plans once with extra temporary circles; the stored map is not changed.
    PathResult planAround(Vec2 start, Vec2 goal, const std::vector<Vec2>& centers,
                          double radius) const;
    bool onMapChanged(const MapChange& change);
    int mapRevision() const noexcept;

private:
    Scenario scenario_;
    std::unique_ptr<GridMap> grid_;
    std::unique_ptr<AStarSolver> solver_;
    int mapRevision_ = 0;
};

#endif
