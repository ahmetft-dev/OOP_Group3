#include "navigation/DynamicReplanner.h"

#include <utility>

DynamicReplanner::DynamicReplanner(const Scenario& scenario)
    : scenario_(scenario),
      grid_(std::make_unique<GridMap>(scenario_)),
      solver_(std::make_unique<AStarSolver>(*grid_, scenario_.radarZones)) {}

PathResult DynamicReplanner::planPath(Vec2 start, Vec2 goal) const {
    return solver_->findPath(start, goal);
}

PathResult DynamicReplanner::planAround(Vec2 start, Vec2 goal, const std::vector<Vec2>& centers,
                                        double radius) const {
    Scenario crowded = scenario_;
    for (const Vec2 center : centers) {
        crowded.obstacles.push_back({"hovering", ZoneShape::Circle, center, 0.0, 0.0, radius});
    }
    const GridMap grid(crowded);
    const AStarSolver solver(grid, crowded.radarZones);
    return solver.findPath(start, goal);
}

bool DynamicReplanner::onMapChanged(const MapChange& change) {
    if (change.mapRevision <= mapRevision_) {
        return false;
    }

    Scenario updated = scenario_;
    updated.obstacles = change.obstacles;
    updated.noFlyZones = change.noFlyZones;
    updated.radarZones = change.threats;

    auto nextGrid = std::make_unique<GridMap>(updated);
    auto nextSolver = std::make_unique<AStarSolver>(*nextGrid, updated.radarZones);

    scenario_ = std::move(updated);
    grid_.swap(nextGrid);
    solver_.swap(nextSolver);
    mapRevision_ = change.mapRevision;

    return true;
}

int DynamicReplanner::mapRevision() const noexcept {
    return mapRevision_;
}
