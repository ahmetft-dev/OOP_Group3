
#ifndef GRID_MAP_H
#define GRID_MAP_H

#include "io/Scenario.h"

#include <cstddef>
#include <optional>
#include <vector>

class GridMap {
public:
    struct Cell {
        int row = 0;
        int col = 0;
    };

    explicit GridMap(const Scenario& scenario);

    int rows() const noexcept;
    int cols() const noexcept;

    bool isInside(int row, int col) const noexcept;

    std::optional<Cell> worldToCell(Vec2 point) const noexcept;

    Vec2 cellToWorld(Cell cell) const;

    bool isWalkable(Cell cell) const noexcept;

private:
    MapSpec map_;

    int rows_ = 0;
    int cols_ = 0;

    std::vector<unsigned char> blocked_;

    std::size_t index(Cell cell) const noexcept;

    bool intersectsZone(
        Cell cell,
        const ZoneSpec& zone
    ) const;
};

#endif
