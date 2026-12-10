
#include "navigation/AStarSolver.h"

#include <iostream>
#include <stdexcept>

void check(bool ok, const char* message) {
    if (!ok) {
        throw std::runtime_error(message);
    }
}

int main() {
    try {
        Scenario scene;
        scene.map = {100.0, 100.0, 10.0};

        GridMap grid(scene);
        AStarSolver solver(grid);

        auto simple = solver.findPath({5, 5}, {95, 95});

        check(simple.success, "Empty map");
        check(simple.waypoints.front().x == 5, "Exact start");
        check(simple.waypoints.back().x == 95, "Exact goal");

        check(
            solver.findPath({5, 5}, {5, 5}).waypoints.size() == 1,
            "Same position"
        );

        check(
            !solver.findPath({-1, 5}, {95, 95}).success,
            "Invalid start"
        );

        ZoneSpec wall;
        wall.shape = ZoneShape::Rectangle;
        wall.position = {40, 0};
        wall.width = 20;
        wall.height = 80;

        scene.obstacles.push_back(wall);

        GridMap grid2(scene);
        AStarSolver solver2(grid2);

        auto around = solver2.findPath({5, 5}, {95, 5});

        check(around.success, "Route around wall");

        for (const auto& point : around.waypoints) {
            const auto cell = grid2.worldToCell(point);

            check(
                cell.has_value() && grid2.isWalkable(*cell),
                "No blocked waypoint"
            );
        }

        wall.height = 100;
        scene.obstacles = {wall};

        GridMap grid3(scene);
        AStarSolver solver3(grid3);

        check(
            !solver3.findPath({5, 5}, {95, 5}).success,
            "Unreachable goal"
        );

        Scenario threatScene;
        threatScene.map = {100.0, 100.0, 10.0};

        GridMap openMap(threatScene);

        ThreatZone threat;
        threat.center = {50, 50};
        threat.radius = 25;
        threat.cost = 100;

        AStarSolver avoidRadar(openMap, {threat});

        const auto path = avoidRadar.findPath({5, 55}, {95, 55});

        check(path.success, "Radar cost route");

        bool detoured = false;

        for (const auto& p : path.waypoints) {
            if (p.y < 25 || p.y > 75) {
                detoured = true;
            }
        }

        check(detoured, "Radar penalty influences route");

        std::cout << "AStarSolver tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr << ex.what() << '\n';
        return 1;
    }
}
