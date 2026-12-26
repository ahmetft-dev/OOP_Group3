// Five-UAV turn: the selected formation must keep its shape through a corner.
// Team acceptance at 34 s: five members, position error <= 15 (Circle and V),
// Circle neighbour spacing 60-80. Run with --report for the whole timeline.
#include "navigation/NavigationRuntime.h"
#include "navigation/FormationController.h"
#include "io/ScenarioLoader.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

constexpr double dt = 0.05;

struct Shape {
    std::size_t members = 0;
    double meanError = 0.0;
    double maxError = 0.0;
    double minSpacing = std::numeric_limits<double>::infinity();
    double maxSpacing = 0.0;
};

Shape measure(const NavigationRuntime& runtime, FormationType type) {
    const auto world = runtime.getSnapshot();
    WorldSnapshot axis;
    axis.uavs = world.uavs;   // leader heading is the formation axis once settled
    const FormationController controller(type == FormationType::Circle ? 70.0 : 60.0);
    const auto targets = controller.calculateTargets(axis, 1, type);
    Shape shape;
    shape.members = runtime.formationStatus().members.size();
    for (std::size_t i = 0; i < world.uavs.size(); ++i) {
        const double error = world.uavs[i].position.distanceTo(targets[i].position);
        shape.meanError += error / 4.0;
        shape.maxError = std::max(shape.maxError, error);
        const double spacing = world.uavs[i].position.distanceTo(
            world.uavs[(i + 1) % world.uavs.size()].position);
        shape.minSpacing = std::min(shape.minSpacing, spacing);
        shape.maxSpacing = std::max(shape.maxSpacing, spacing);
    }
    return shape;
}

bool run(FormationType type, bool report) {
    const auto loaded = ScenarioLoader{}.loadFromFile(AEROGRID_CIRCLE_SCENARIO_PATH);
    if (!loaded.ok()) throw std::runtime_error("Cannot load the five-UAV fixture");
    Scenario scenario = *loaded.scenario;
    scenario.formation = type;
    if (type == FormationType::V) {
        const std::array<Vec2, 5> start{{{400, 400}, {340, 460}, {340, 340}, {280, 520}, {280, 280}}};
        for (std::size_t i = 0; i < 5; ++i) scenario.uavs[i].position = start[i];
    }
    NavigationRuntime runtime(scenario);
    runtime.start();
    const std::array<Vec2, 5> goals{{{1150, 990}, {1010, 1100}, {850, 1100}, {630, 1130}, {500, 990}}};
    const char* name = type == FormationType::V ? "V" : "Circle";
    int phase = 0;
    bool accepted = false;
    double closest = std::numeric_limits<double>::infinity();
    double splitAt = -1.0;
    for (int tick = 1; tick <= 2400; ++tick) {
        const Vec2 leader = runtime.getSnapshot().uavs.front().position;
        if (phase == 0 && leader.x >= 680.0) {
            for (int id = 1; id <= 5; ++id) runtime.setTarget(id, {720.0, 1100.0});
            phase = 1;
        }
        if (phase == 1 && leader.y >= 755.0) {
            for (int id = 1; id <= 5; ++id) runtime.setTarget(id, goals[static_cast<std::size_t>(id - 1)]);
            phase = 2;
            splitAt = tick * dt;
        }
        runtime.step(dt);
        const auto world = runtime.getSnapshot();
        for (std::size_t i = 0; i < world.uavs.size(); ++i)
            for (std::size_t j = i + 1; j < world.uavs.size(); ++j)
                closest = std::min(closest, world.uavs[i].position.distanceTo(world.uavs[j].position));
        const bool checkpoint = tick == 680;
        if (checkpoint || (report && tick % 80 == 0 && tick <= 1600)) {
            const Shape s = measure(runtime, type);
            std::cout << name << " t=" << tick * dt << " phase=" << phase
                      << " members=" << s.members << " error mean=" << s.meanError
                      << " max=" << s.maxError << " spacing=" << s.minSpacing
                      << '-' << s.maxSpacing << '\n';
            if (checkpoint) {
                accepted = phase < 2 && s.members == 5 && s.maxError <= 15.0 &&
                    (type != FormationType::Circle ||
                     (s.minSpacing >= 60.0 && s.maxSpacing <= 80.0));
            }
        }
    }
    int completed = 0;
    for (const auto& uav : runtime.getSnapshot().uavs)
        completed += uav.flightMode == FlightMode::Completed;
    std::cout << name << " split=" << splitAt << "s min=" << closest
              << " completed=" << completed << "/5 accepted=" << accepted << '\n';
    return accepted && closest >= 20.0 && completed == 5;
}

} // namespace

int main(int argc, char** argv) {
    try {
        const bool report = argc > 1 && std::string(argv[1]) == "--report";
        const bool circle = run(FormationType::Circle, report);
        const bool v = run(FormationType::V, report);
        if (!circle || !v) {
            std::cerr << "Formation geometry test failed\n";
            return 1;
        }
        std::cout << "Formation geometry tests passed\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Formation geometry test failed: " << ex.what() << '\n';
        return 1;
    }
}
