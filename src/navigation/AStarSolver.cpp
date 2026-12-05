
#include "navigation/AStarSolver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace {

struct QueueNode {
    int index;
    double g;
    double f;
};

struct LowestF {
    bool operator()(const QueueNode& a, const QueueNode& b) const {
        return a.f > b.f;
    }
};

constexpr std::array<GridMap::Cell, 8> directions{{
    {-1, 0},
    {1, 0},
    {0, -1},
    {0, 1},
    {-1, -1},
    {-1, 1},
    {1, -1},
    {1, 1}
}};

}

AStarSolver::AStarSolver(const GridMap& grid, std::vector<ThreatZone> threats)
    : grid_(grid), threats_(std::move(threats)) {

    for (const auto& threat : threats_) {
        if (!std::isfinite(threat.radius) || threat.radius <= 0.0 ||
            !std::isfinite(threat.cost) || threat.cost < 0.0 ||
            !std::isfinite(threat.center.x) || !std::isfinite(threat.center.y)) {
            throw std::invalid_argument("Invalid radar threat");
        }
    }
}

double AStarSolver::stepCost(GridMap::Cell from, GridMap::Cell to) const {
    const Vec2 a = grid_.cellToWorld(from);
    const Vec2 b = grid_.cellToWorld(to);

    const double length = a.distanceTo(b);
    const Vec2 midpoint = (a + b) * 0.5;

    double multiplier = 1.0;

    for (const auto& threat : threats_) {
        if (midpoint.distanceTo(threat.center) <= threat.radius) {
            multiplier += threat.cost;
        }
    }

    return length * multiplier;
}

PathResult AStarSolver::findPath(Vec2 start, Vec2 goal) const {
    const auto startCell = grid_.worldToCell(start);
    const auto goalCell = grid_.worldToCell(goal);

    if (!startCell || !goalCell) {
        return {false, {}, "Start or goal outside map"};
    }

    if (!grid_.isWalkable(*startCell) || !grid_.isWalkable(*goalCell)) {
        return {false, {}, "Start or goal is blocked"};
    }

    if (start.x == goal.x && start.y == goal.y) {
        return {true, {start}, {}};
    }

    const int cols = grid_.cols();
    const int total = grid_.rows() * cols;

    auto index = [cols](GridMap::Cell c) {
        return c.row * cols + c.col;
    };

    auto cell = [cols](int i) {
        return GridMap::Cell{i / cols, i % cols};
    };

    const int source = index(*startCell);
    const int target = index(*goalCell);

    const Vec2 goalCenter = grid_.cellToWorld(*goalCell);

    auto heuristic = [&](GridMap::Cell c) {
        return grid_.cellToWorld(c).distanceTo(goalCenter);
    };

    std::vector<double> score(
        static_cast<std::size_t>(total),
        std::numeric_limits<double>::infinity()
    );

    std::vector<int> parent(static_cast<std::size_t>(total), -1);

    std::priority_queue<QueueNode, std::vector<QueueNode>, LowestF> open;

    score[source] = 0.0;
    open.push({source, 0.0, heuristic(*startCell)});

    while (!open.empty()) {
        const QueueNode current = open.top();
        open.pop();

        if (current.g > score[current.index]) {
            continue;
        }

        if (current.index == target) {
            break;
        }

        const GridMap::Cell from = cell(current.index);

        for (const auto& dir : directions) {
            GridMap::Cell next{from.row + dir.row, from.col + dir.col};

            if (!grid_.isWalkable(next)) {
                continue;
            }

            if (dir.row != 0 && dir.col != 0) {
                if (!grid_.isWalkable({from.row + dir.row, from.col}) ||
                    !grid_.isWalkable({from.row, from.col + dir.col})) {
                    continue;
                }
            }

            const int ni = index(next);
            const double tentative = score[current.index] + stepCost(from, next);

            if (tentative < score[ni]) {
                score[ni] = tentative;
                parent[ni] = current.index;

                open.push({ni, tentative, tentative + heuristic(next)});
            }
        }
    }

    if (!std::isfinite(score[target])) {
        return {false, {}, "No route found"};
    }

    std::vector<int> reversed;

    for (int i = target; i != -1; i = parent[i]) {
        reversed.push_back(i);
    }

    std::reverse(reversed.begin(), reversed.end());

    PathResult result;
    result.success = true;
    result.waypoints.push_back(start);

    if (source != target) {
        for (int i : reversed) {
            const Vec2 center = grid_.cellToWorld(cell(i));

            if (result.waypoints.back().distanceTo(center) > 1e-9) {
                result.waypoints.push_back(center);
            }
        }
    }

    if (result.waypoints.back().distanceTo(goal) > 1e-9) {
        result.waypoints.push_back(goal);
    }

    return result;
}
