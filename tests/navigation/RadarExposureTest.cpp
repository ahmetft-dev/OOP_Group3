// Five-UAV shared turn with a small, costly radar disc beside the route.
#include "navigation/NavigationRuntime.h"
#include "io/ScenarioLoader.h"

#include <algorithm>
#include <array>
#include <iostream>
#include <limits>
#include <stdexcept>

int main() {
    try {
        const auto loaded = ScenarioLoader{}.loadFromFile(AEROGRID_CIRCLE_SCENARIO_PATH);
        if (!loaded.ok()) throw std::runtime_error("Cannot load the Circle fixture");
        bool passed = true;
        for (const auto formation : {FormationType::Circle, FormationType::None}) {
            Scenario scenario = *loaded.scenario;
            scenario.formation = formation;
            scenario.radarZones.push_back({"cost", {605.0, 455.0}, 45.0, 50.0});
            NavigationRuntime runtime(scenario);
            runtime.start();
            const std::array<Vec2, 5> goals{{{1150, 990}, {1010, 1100}, {850, 1100},
                                             {630, 1130}, {500, 990}}};
            int phase = 0, completed = 0;
            double inside = 0.0;
            double closest = std::numeric_limits<double>::infinity();
            for (int tick = 0; tick < 3600; ++tick) {
                const auto before = runtime.getSnapshot();
                if (phase == 0 && before.uavs[0].position.x >= 680.0) {
                    for (int id = 1; id <= 5; ++id) runtime.setTarget(id, {720.0, 1100.0});
                    phase = 1;
                }
                if (phase == 1 && before.uavs[0].position.y >= 755.0) {
                    for (int id = 1; id <= 5; ++id)
                        runtime.setTarget(id, goals[static_cast<std::size_t>(id - 1)]);
                    phase = 2;
                }
                runtime.step(0.05);
                const auto world = runtime.getSnapshot();
                for (std::size_t i = 0; i < world.uavs.size(); ++i) {
                    if (world.uavs[i].position.distanceTo({605, 455}) <= 45.0) inside += 0.05;
                    for (std::size_t j = i + 1; j < world.uavs.size(); ++j)
                        closest = std::min(closest,
                            world.uavs[i].position.distanceTo(world.uavs[j].position));
                }
            }
            for (const auto& uav : runtime.getSnapshot().uavs)
                completed += uav.flightMode == FlightMode::Completed;
            std::cout << "formation=" << static_cast<int>(formation) << " radarSeconds=" << inside
                      << " min=" << closest << " completed=" << completed << "/5\n";
            passed = passed && inside <= 0.0 && closest >= 20.0 && completed == 5;
        }
        if (!passed) throw std::runtime_error("Avoidable radar exposure, separation or missions");
        std::cout << "Radar exposure tests passed\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Radar exposure test failed: " << ex.what() << '\n';
        return 1;
    }
}
