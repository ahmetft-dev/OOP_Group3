#include "navigation/DynamicReplanner.h"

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

        DynamicReplanner replanner(scenario);

        check(replanner.mapRevision() == 0, "Initial revision");
        check(replanner.planPath({5, 55}, {95, 55}).success, "Initial route");

        ZoneSpec wall;
        wall.shape = ZoneShape::Rectangle;
        wall.position = {40, 0};
        wall.width = 20;
        wall.height = 80;

        MapChange change;
        change.mapRevision = 1;
        change.obstacles.push_back(wall);

        check(replanner.onMapChanged(change), "Apply first map change");
        check(replanner.mapRevision() == 1, "Revision advanced");

        const PathResult detour = replanner.planPath({5, 55}, {95, 55});
        check(detour.success, "Route around new obstacle");

        bool belowWall = false;

        for (const auto& point : detour.waypoints) {
            if (point.y >= 85.0) {
                belowWall = true;
            }
        }

        check(belowWall, "Route moves below wall");

        MapChange stale;
        stale.mapRevision = 1;

        check(!replanner.onMapChanged(stale), "Ignore duplicate revision");
        check(replanner.mapRevision() == 1, "Revision unchanged");

        wall.height = 100;
        change.mapRevision = 2;
        change.obstacles = {wall};

        check(replanner.onMapChanged(change), "Apply complete wall");
        check(!replanner.planPath({5, 55}, {95, 55}).success, "Unreachable route");

        MapChange invalid;
        invalid.mapRevision = 3;

        ThreatZone bad;
        bad.center = {50, 55};
        bad.radius = 20;
        bad.cost = -1;

        invalid.threats.push_back(bad);

        bool rejected = false;

        try {
            replanner.onMapChanged(invalid);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Reject invalid change");
        check(replanner.mapRevision() == 2, "Failed update is atomic");
        check(!replanner.planPath({5, 55}, {95, 55}).success, "Old state remains");

        MapChange recover;
        recover.mapRevision = 3;

        check(replanner.onMapChanged(recover), "Clear blocked map");
        check(replanner.planPath({5, 55}, {95, 55}).success, "Route restored");

        MapChange radarChange;
        radarChange.mapRevision = 4;

        ThreatZone radar;
        radar.center = {50, 55};
        radar.radius = 25;
        radar.cost = 100;

        radarChange.threats.push_back(radar);

        check(replanner.onMapChanged(radarChange), "Apply radar threat");

        const PathResult radarPath = replanner.planPath({5, 55}, {95, 55});
        check(radarPath.success, "Radar cost route");

        bool radarDetour = false;

        for (const auto& point : radarPath.waypoints) {
            if (point.y <= 25.0 || point.y >= 85.0) {
                radarDetour = true;
            }
        }

        check(radarDetour, "Radar changes the route");

        std::cout << "DynamicReplanner tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr << "DynamicReplanner test failed: " << ex.what() << '\n';
        return 1;
    }
}