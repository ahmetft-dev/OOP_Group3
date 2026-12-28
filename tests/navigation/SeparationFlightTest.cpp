// Real NavigationRuntime flights: the 20-unit limit, progress and waiting.
#include "navigation/NavigationRuntime.h"
#include "io/ScenarioLoader.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
constexpr double dt = 0.05;

void check(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

struct Flight {
    double minDistance = std::numeric_limits<double>::infinity();
    int completed = 0;
    std::size_t waiting = 0;
};

// Closest approach of two aircraft that both moved in a straight line.
double between(Vec2 a0, Vec2 a1, Vec2 b0, Vec2 b1) {
    const Vec2 from = a0 - b0;
    const Vec2 delta = (a1 - a0) - (b1 - b0);
    const double squared = delta.x * delta.x + delta.y * delta.y;
    const double t = squared > 1e-12
        ? std::clamp(-(from.x * delta.x + from.y * delta.y) / squared, 0.0, 1.0) : 0.0;
    return (from + delta * t).length();
}

Flight fly(const Scenario& scenario, double seconds) {
    NavigationRuntime runtime(scenario);
    runtime.start();
    Flight flight;
    auto previous = runtime.getSnapshot();
    for (int tick = 0; tick < std::lround(seconds / dt); ++tick) {
        runtime.step(dt);
        const auto world = runtime.getSnapshot();
        for (std::size_t i = 0; i < world.uavs.size(); ++i)
            for (std::size_t j = i + 1; j < world.uavs.size(); ++j)
                flight.minDistance = std::min(flight.minDistance,
                    between(previous.uavs[i].position, world.uavs[i].position,
                            previous.uavs[j].position, world.uavs[j].position));
        previous = world;
    }
    for (const auto& uav : previous.uavs)
        flight.completed += uav.flightMode == FlightMode::Completed;
    flight.waiting = runtime.waitingUavIds().size();
    return flight;
}

Scenario load(const std::string& name, FormationType formation) {
    const auto loaded = ScenarioLoader{}.loadFromFile(
        std::string(AEROGRID_SCENARIO_DIR) + "/" + name + ".json");
    check(loaded.ok(), "Cannot load scenario " + name);
    Scenario scenario = *loaded.scenario;
    scenario.formation = formation;
    return scenario;
}

UAVSpec uav(int id, Vec2 position, Vec2 target) {
    UAVSpec spec;
    spec.id = id;
    spec.type = UAVType::Recon;
    spec.position = position;
    spec.target = target;
    spec.maxSpeed = 40.0;
    spec.batteryPct = 100.0;
    spec.commRange = 500.0;
    return spec;
}

Scenario open(std::initializer_list<UAVSpec> uavs) {
    Scenario scenario;
    scenario.map = {600.0, 400.0, 20.0};
    scenario.base.position = {20.0, 20.0};
    scenario.base.commRange = 700.0;
    scenario.uavs = uavs;
    return scenario;
}

void require(const Flight& flight, int completed, const std::string& name) {
    std::cout << name << ": min=" << flight.minDistance << " completed=" << flight.completed
              << " waiting=" << flight.waiting << '\n';
    check(flight.minDistance >= 20.0, name + ": separation below 20");
    check(flight.completed >= completed, name + ": missions did not finish");
}
} // namespace

int main() {
    try {
        require(fly(open({uav(1, {100, 200}, {500, 200}), uav(2, {500, 200}, {100, 200})}), 60),
                2, "head-on");
        require(fly(open({uav(1, {100, 200}, {500, 200}), uav(2, {300, 40}, {300, 360})}), 60),
                2, "crossing");
        const Flight shared = fly(open({uav(1, {100, 150}, {300, 200}),
                                        uav(2, {100, 250}, {300, 200})}), 60);
        require(shared, 1, "shared target");
        check(shared.completed == 1 && shared.waiting == 1,
              "The second UAV must wait, not fake completion");

        for (const auto formation : {FormationType::None, FormationType::V, FormationType::Circle}) {
            const std::string mode = std::to_string(static_cast<int>(formation));
            require(fly(load("formation_escort", formation), 180), 1, "formation_escort " + mode);
            require(fly(load("circle_patrol_relay", formation), 180), 4, "patrol_relay " + mode);
            require(fly(load("swarm_test", formation), 180), 8, "swarm " + mode);
        }
        std::cout << "Separation flight tests passed\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Separation flight test failed: " << ex.what() << '\n';
        return 1;
    }
}
