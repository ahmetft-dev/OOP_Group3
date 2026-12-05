
#include "navigation/FormationController.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool near(double a, double b) {
    return std::abs(a - b) < 1e-8;
}

int main() {
    try {
        WorldSnapshot world;

        for (int id : {4, 1, 3, 2, 5}) {
            UAVSnapshot uav;
            uav.id = id;
            uav.position = {100.0 + id, 100.0};
            world.uavs.push_back(uav);
        }

        world.uavs[1].position = {100.0, 100.0};
        world.uavs[1].headingRad = 0.0;

        FormationController controller(20.0);

        check(controller.calculateTargets(world, 1, FormationType::None).empty(), "None formation");

        const auto v = controller.calculateTargets(world, 1, FormationType::V);

        check(v.size() == 5, "V target count");
        check(v[0].uavId == 1 && near(v[0].position.x, 100.0), "Leader stays at apex");
        check(v[1].uavId == 2 && near(v[1].position.x, 80.0) && near(v[1].position.y, 120.0), "First right wing");
        check(v[2].uavId == 3 && near(v[2].position.x, 80.0) && near(v[2].position.y, 80.0), "First left wing");
        check(v[3].uavId == 4 && near(v[3].position.x, 60.0) && near(v[3].position.y, 140.0), "Second right wing");
        check(v[4].uavId == 5 && near(v[4].position.x, 60.0) && near(v[4].position.y, 60.0), "Second left wing");

        check(near(world.uavs[0].position.x, 104.0), "World remains unchanged");

        world.uavs[1].headingRad = std::acos(-1.0) / 2.0;

        const auto rotated = controller.calculateTargets(world, 1, FormationType::V);
        check(near(rotated[1].position.x, 80.0) && near(rotated[1].position.y, 80.0), "V rotates with leader");

        const auto circle = controller.calculateTargets(world, 1, FormationType::Circle);

        check(circle.size() == 5, "Circle target count");
        check(near(circle[0].position.x, 100.0) && near(circle[0].position.y, 100.0), "Leader stays on circle");

        for (std::size_t i = 0; i < circle.size(); ++i) {
            const auto& a = circle[i].position;
            const auto& b = circle[(i + 1) % circle.size()].position;

            check(near(a.distanceTo(b), 20.0), "Equal circle spacing");
        }

        WorldSnapshot one;
        one.uavs.push_back(world.uavs[1]);

        check(controller.calculateTargets(one, 1, FormationType::Circle).size() == 1, "Single UAV circle");

        bool rejected = false;

        try {
            controller.calculateTargets(world, 999, FormationType::V);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Unknown leader rejected");

        world.uavs.push_back(world.uavs.front());
        rejected = false;

        try {
            controller.calculateTargets(world, 1, FormationType::Circle);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Duplicate IDs rejected");

        rejected = false;

        try {
            FormationController invalid(0.0);
            (void)invalid;
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Invalid spacing rejected");

        std::cout << "FormationController tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr << "FormationController test failed: " << ex.what() << '\n';
        return 1;
    }
}
