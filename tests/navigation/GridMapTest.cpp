
#include "navigation/GridMap.h"

#include <iostream>
#include <stdexcept>

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

int main() {
    try {
        Scenario scenario;

        scenario.map = {100.0, 100.0, 10.0};

        GridMap empty(scenario);

        check(
            empty.rows() == 10 && empty.cols() == 10,
            "Grid dimensions"
        );

        check(empty.isInside(0, 0), "Origin cell");

        check(!empty.isInside(10, 0), "Outside cell");

        check(
            !empty.worldToCell({-1.0, 0.0}).has_value(),
            "Negative position"
        );

        check(
            !empty.worldToCell({100.0, 0.0}).has_value(),
            "Right boundary"
        );

        const auto cell =
            empty.worldToCell({25.0, 35.0});

        check(cell.has_value(), "Valid world position");

        check(
            cell->row == 3 && cell->col == 2,
            "World to cell"
        );

        const Vec2 center = empty.cellToWorld(*cell);

        check(
            center.x == 25.0 && center.y == 35.0,
            "Cell to world"
        );

        ZoneSpec obstacle;

        obstacle.shape = ZoneShape::Rectangle;
        obstacle.position = {40.0, 40.0};
        obstacle.width = 20.0;
        obstacle.height = 20.0;

        scenario.obstacles.push_back(obstacle);

        ZoneSpec noFly;

        noFly.shape = ZoneShape::Circle;
        noFly.position = {80.0, 80.0};
        noFly.radius = 5.0;

        scenario.noFlyZones.push_back(noFly);

        GridMap blocked(scenario);

        check(
            !blocked.isWalkable({4, 4}),
            "Rectangle obstacle"
        );

        check(
            !blocked.isWalkable({8, 8}),
            "Circular no-fly zone"
        );

        check(
            blocked.isWalkable({0, 0}),
            "Free cell"
        );

        check(
            !blocked.isWalkable({-1, 0}),
            "Outside is not walkable"
        );

        scenario.map = {95.0, 95.0, 10.0};

        GridMap partial(scenario);

        const Vec2 lastCenter =
            partial.cellToWorld({9, 9});

        check(
            lastCenter.x == 92.5 &&
            lastCenter.y == 92.5,
            "Partial boundary cell center"
        );

        scenario.map.cellSize = 0.0;

        bool rejected = false;

        try {
            GridMap invalid(scenario);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(
            rejected,
            "Invalid cell size must be rejected"
        );

        std::cout << "GridMap tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr
            << "GridMap test failed: "
            << ex.what() << '\n';

        return 1;
    }
}
