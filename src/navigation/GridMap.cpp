
#include "navigation/GridMap.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

bool validZone(const ZoneSpec& zone) {
    if (!std::isfinite(zone.position.x) ||
        !std::isfinite(zone.position.y)) {
        return false;
    }

    if (zone.shape == ZoneShape::Rectangle) {
        return std::isfinite(zone.width) &&
               std::isfinite(zone.height) &&
               zone.width > 0.0 &&
               zone.height > 0.0;
    }

    if (zone.shape == ZoneShape::Circle) {
        return std::isfinite(zone.radius) &&
               zone.radius > 0.0;
    }

    return false;
}

}

GridMap::GridMap(const Scenario& scenario)
    : map_(scenario.map) {

    if (!std::isfinite(map_.width) ||
        !std::isfinite(map_.height) ||
        !std::isfinite(map_.cellSize) ||
        map_.width <= 0.0 ||
        map_.height <= 0.0 ||
        map_.cellSize <= 0.0) {

        throw std::invalid_argument("Invalid map dimensions or cell size");
    }

    const double cols =
        std::ceil(map_.width / map_.cellSize);

    const double rows =
        std::ceil(map_.height / map_.cellSize);

    if (!std::isfinite(cols) ||
        !std::isfinite(rows) ||
        cols > std::numeric_limits<int>::max() ||
        rows > std::numeric_limits<int>::max()) {

        throw std::invalid_argument("Grid is too large");
    }

    cols_ = static_cast<int>(cols);
    rows_ = static_cast<int>(rows);

    for (const auto& zone : scenario.obstacles) {
        if (!validZone(zone)) {
            throw std::invalid_argument("Invalid obstacle");
        }
    }

    for (const auto& zone : scenario.noFlyZones) {
        if (!validZone(zone)) {
            throw std::invalid_argument("Invalid no-fly zone");
        }
    }

    const auto totalCells =
        static_cast<std::size_t>(rows_) *
        static_cast<std::size_t>(cols_);

    blocked_.assign(totalCells, 0);

    for (int row = 0; row < rows_; ++row) {
        for (int col = 0; col < cols_; ++col) {

            const Cell cell{row, col};

            for (const auto& zone : scenario.obstacles) {
                if (intersectsZone(cell, zone)) {
                    blocked_[index(cell)] = 1;
                    break;
                }
            }

            if (blocked_[index(cell)] != 0) {
                continue;
            }

            for (const auto& zone : scenario.noFlyZones) {
                if (intersectsZone(cell, zone)) {
                    blocked_[index(cell)] = 1;
                    break;
                }
            }
        }
    }
}

int GridMap::rows() const noexcept {
    return rows_;
}

int GridMap::cols() const noexcept {
    return cols_;
}

bool GridMap::isInside(int row, int col) const noexcept {
    return row >= 0 &&
           row < rows_ &&
           col >= 0 &&
           col < cols_;
}

std::optional<GridMap::Cell> 

GridMap::worldToCell(Vec2 point) const noexcept {
    if (!std::isfinite(point.x) ||
        !std::isfinite(point.y) ||
        point.x < 0.0 ||
        point.y < 0.0 ||
        point.x >= map_.width ||
        point.y >= map_.height) {

        return std::nullopt;
    }

    return Cell{
        static_cast<int>(point.y / map_.cellSize),
        static_cast<int>(point.x / map_.cellSize)
    };
}

Vec2 GridMap::cellToWorld(Cell cell) const {

    if (!isInside(cell.row, cell.col)) {
        throw std::out_of_range("Cell is outside the map");
    }

    const double left = cell.col * map_.cellSize;
    const double top = cell.row * map_.cellSize;

    const double right =
        std::min(left + map_.cellSize, map_.width);

    const double bottom =
        std::min(top + map_.cellSize, map_.height);

    return {
        (left + right) / 2.0,
        (top + bottom) / 2.0
    };
}

bool GridMap::isWalkable(Cell cell) const noexcept {

    return isInside(cell.row, cell.col) && blocked_[index(cell)] == 0;
}

std::size_t GridMap::index(Cell cell) const noexcept {

    return static_cast<std::size_t>(cell.row) *
           static_cast<std::size_t>(cols_) +
           static_cast<std::size_t>(cell.col);
}

bool GridMap::intersectsZone(
    Cell cell,
    const ZoneSpec& zone
) const {

    const double left = cell.col * map_.cellSize;
    const double top = cell.row * map_.cellSize;

    const double right = std::min(left + map_.cellSize, map_.width);

    const double bottom = std::min(top + map_.cellSize, map_.height);

    if (zone.shape == ZoneShape::Rectangle) {
        return left < zone.position.x + zone.width &&
               right > zone.position.x &&
               top < zone.position.y + zone.height &&
               bottom > zone.position.y;
    }

    const double nearestX = std::clamp(zone.position.x, left, right);

    const double nearestY = std::clamp(zone.position.y, top, bottom);

    const double dx = nearestX - zone.position.x;
    const double dy = nearestY - zone.position.y;

    return dx * dx + dy * dy <= zone.radius * zone.radius;
}
