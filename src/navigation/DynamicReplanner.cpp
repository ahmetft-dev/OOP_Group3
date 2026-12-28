#include "navigation/DynamicReplanner.h"

#include "ZoneGeometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace {

// How far (in cells) to look for open space around a partly blocked cell.
constexpr int linkReach = 3;

// One way onto the grid: the point itself, or an open cell centre linked to it.
struct Link {
    Vec2 node;
    double length = 0.0;
};

struct Endpoint {
    std::vector<Link> links;
    std::string reason;   // filled when there is no way onto the grid
};

const ZoneSpec* zoneContaining(const Scenario& scenario, Vec2 point, const char*& kind) {
    for (const auto& zone : scenario.obstacles) {
        if (segmentHitsZone(point, point, zone)) {
            kind = "obstacle";
            return &zone;
        }
    }
    for (const auto& zone : scenario.noFlyZones) {
        if (segmentHitsZone(point, point, zone)) {
            kind = "no-fly zone";
            return &zone;
        }
    }
    return nullptr;
}

bool clearSegment(const Scenario& scenario, Vec2 from, Vec2 to) {
    const auto hit = [from, to](const ZoneSpec& zone) { return segmentHitsZone(from, to, zone); };
    return std::none_of(scenario.obstacles.begin(), scenario.obstacles.end(), hit) &&
           std::none_of(scenario.noFlyZones.begin(), scenario.noFlyZones.end(), hit);
}

// A blocked cell does not mean a blocked point: a zone may only clip the cell.
Endpoint resolve(const Scenario& scenario, const GridMap& grid, Vec2 point,
                 const std::string& name) {
    const auto cell = grid.worldToCell(point);
    if (!cell) return {{}, name + " is outside the map"};
    const char* kind = "";
    if (const ZoneSpec* zone = zoneContaining(scenario, point, kind))
        return {{}, name + " is inside " + kind + " " + zone->id};
    if (grid.isWalkable(*cell)) return {{{point, 0.0}}, {}};

    Endpoint result;
    for (int row = cell->row - linkReach; row <= cell->row + linkReach; ++row) {
        for (int col = cell->col - linkReach; col <= cell->col + linkReach; ++col) {
            if (!grid.isWalkable({row, col})) continue;
            const Vec2 centre = grid.cellToWorld({row, col});
            if (clearSegment(scenario, point, centre))
                result.links.push_back({centre, point.distanceTo(centre)});
        }
    }
    if (result.links.empty())
        result.reason = name + " cell is partly blocked and no clear link leads to open space";
    return result;
}

double routeCost(const Scenario& scenario, const std::vector<Vec2>& points) {
    double total = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        const Vec2 middle = (points[i - 1] + points[i]) * 0.5;
        double multiplier = 1.0;
        for (const auto& threat : scenario.radarZones) {
            if (middle.distanceTo(threat.center) <= threat.radius) multiplier += threat.cost;
        }
        total += points[i - 1].distanceTo(points[i]) * multiplier;
    }
    return total;
}

PathResult planOn(const Scenario& scenario, const GridMap& grid, const AStarSolver& solver,
                  Vec2 start, Vec2 goal) {
    const Endpoint from = resolve(scenario, grid, start, "Start");
    if (from.links.empty()) return {false, {}, from.reason};
    const Endpoint to = resolve(scenario, grid, goal, "Goal");
    if (to.links.empty()) return {false, {}, to.reason};
    // Both cells are open: the plain search is the whole answer.
    if (from.links.front().length == 0.0 && to.links.front().length == 0.0)
        return solver.findPath(start, goal);

    // Cheapest lower bound first, so that few searches are needed.
    struct Pair {
        double bound;
        std::size_t first;
        std::size_t last;
    };
    std::vector<Pair> pairs;
    for (std::size_t i = 0; i < from.links.size(); ++i) {
        for (std::size_t j = 0; j < to.links.size(); ++j) {
            pairs.push_back({from.links[i].length + to.links[j].length +
                             from.links[i].node.distanceTo(to.links[j].node), i, j});
        }
    }
    std::stable_sort(pairs.begin(), pairs.end(),
                     [](const Pair& a, const Pair& b) { return a.bound < b.bound; });

    PathResult best{false, {}, "No route found"};
    double bestCost = std::numeric_limits<double>::infinity();
    for (const Pair& pair : pairs) {
        if (pair.bound >= bestCost) break;
        PathResult route = solver.findPath(from.links[pair.first].node, to.links[pair.last].node);
        if (!route.success) continue;
        if (from.links[pair.first].length > 0.0)
            route.waypoints.insert(route.waypoints.begin(), start);
        if (to.links[pair.last].length > 0.0) route.waypoints.push_back(goal);
        const double cost = routeCost(scenario, route.waypoints);
        if (cost < bestCost) {
            bestCost = cost;
            best = std::move(route);
        }
    }
    return best;
}

} // namespace

DynamicReplanner::DynamicReplanner(const Scenario& scenario)
    : scenario_(scenario),
      grid_(std::make_unique<GridMap>(scenario_)),
      solver_(std::make_unique<AStarSolver>(*grid_, scenario_.radarZones)) {}

PathResult DynamicReplanner::planPath(Vec2 start, Vec2 goal) const {
    return planOn(scenario_, *grid_, *solver_, start, goal);
}

PathResult DynamicReplanner::planAround(Vec2 start, Vec2 goal, const std::vector<Vec2>& centers,
                                        double radius) const {
    Scenario crowded = scenario_;
    for (const Vec2 center : centers) {
        crowded.obstacles.push_back({"hovering", ZoneShape::Circle, center, 0.0, 0.0, radius});
    }
    const GridMap grid(crowded);
    const AStarSolver solver(grid, crowded.radarZones);
    return planOn(crowded, grid, solver, start, goal);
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
