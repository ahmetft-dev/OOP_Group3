// Scenario mission events applied by NavigationRuntime before movement.
#include "navigation/NavigationRuntime.h"
#include "io/ScenarioLoader.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace {
constexpr int skipped = 77;

void check(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

// Scenarios gain missionEvents with the data module; skip until then.
template <class T, class = void> struct HasEvents : std::false_type {};
template <class T>
struct HasEvents<T, std::void_t<decltype(std::declval<T>().missionEvents)>> : std::true_type {};

template <class S>
void addEvent(S& scenario, const std::string& id, double atLeastX, Vec2 goal) {
    typename decltype(scenario.missionEvents)::value_type event;
    event.id = id;
    event.when.uavId = 1;
    using Axis = decltype(event.when.axis);
    event.when.axis = Axis::X;
    event.when.atLeast = atLeastX;
    typename decltype(event.targets)::value_type update;
    update.uavId = 1;
    update.target = goal;
    event.targets.push_back(update);
    scenario.missionEvents.push_back(event);
}

[[maybe_unused]] Vec2 targetOf(const NavigationRuntime& runtime) {
    return runtime.getSnapshot().uavs.front().target;
}

[[maybe_unused]] bool same(Vec2 a, Vec2 b) { return a.distanceTo(b) < 1e-9; }

template <class S>
void flyUntilX(NavigationRuntime& runtime, double x) {
    for (int tick = 0; tick < 600 && runtime.getSnapshot().uavs.front().position.x < x; ++tick)
        runtime.step(0.05);
}

template <class S>
void testOrderOnceAndReset() {
    S scenario;
    scenario.map = {600.0, 400.0, 20.0};
    scenario.base.position = {20.0, 20.0};
    scenario.base.commRange = 700.0;
    UAVSpec spec;
    spec.id = 1;
    spec.type = UAVType::Recon;
    spec.position = {100.0, 200.0};
    spec.target = {500.0, 200.0};
    spec.maxSpeed = 40.0;
    spec.batteryPct = 100.0;
    spec.commRange = 500.0;
    scenario.uavs = {spec};
    const Vec2 first{500.0, 300.0}, second{500.0, 100.0}, manual{550.0, 350.0};
    addEvent(scenario, "first", 150.0, first);
    addEvent(scenario, "second", 120.0, second);   // ready earlier, listed later

    NavigationRuntime runtime(scenario);
    runtime.step(0.05);
    check(same(targetOf(runtime), spec.target), "A paused runtime must not apply events");
    runtime.start();
    flyUntilX<S>(runtime, 130.0);
    check(same(targetOf(runtime), spec.target), "Events apply in order, not by readiness");
    flyUntilX<S>(runtime, 150.0);
    runtime.step(0.05);
    check(same(targetOf(runtime), second), "Both ready events apply before movement, in order");
    runtime.setTarget(1, manual);
    runtime.step(0.05);
    check(same(targetOf(runtime), manual), "An applied event must not run again");

    runtime.reset();
    check(same(targetOf(runtime), spec.target), "Reset restores the first mission");
    runtime.start();
    flyUntilX<S>(runtime, 150.0);
    runtime.step(0.05);
    check(same(targetOf(runtime), second), "Reset re-arms the events");
}

// The data module's five-UAV demos: finish all missions, keep separation.
[[maybe_unused]] void testDemoScenario(const std::string& name) {
    const std::string path = std::string(AEROGRID_SCENARIO_DIR) + "/" + name + ".json";
    if (!std::ifstream(path).good()) return;
    const auto loaded = ScenarioLoader{}.loadFromFile(path);
    check(loaded.ok(), "Cannot load " + name);
    NavigationRuntime runtime(*loaded.scenario);
    runtime.start();
    double closest = std::numeric_limits<double>::infinity();
    for (int tick = 0; tick < 3600; ++tick) {
        runtime.step(0.05);
        const auto world = runtime.getSnapshot();
        for (std::size_t i = 0; i < world.uavs.size(); ++i)
            for (std::size_t j = i + 1; j < world.uavs.size(); ++j)
                closest = std::min(closest,
                    world.uavs[i].position.distanceTo(world.uavs[j].position));
    }
    int completed = 0;
    for (const auto& uav : runtime.getSnapshot().uavs)
        completed += uav.flightMode == FlightMode::Completed;
    std::cout << name << ": min=" << closest << " completed=" << completed << "/5\n";
    check(closest >= 20.0, name + ": separation below 20");
    check(completed == 5, name + ": missions did not finish");
}

template <class S>
int run() {
    if constexpr (HasEvents<S>::value) {
        testOrderOnceAndReset<S>();
        testDemoScenario("demo_circle_5uav_turn");
        testDemoScenario("demo_v_5uav_turn");
        std::cout << "Mission event tests passed\n";
        return 0;
    } else {
        std::cout << "SKIPPED: Scenario has no missionEvents yet\n";
        return skipped;
    }
}
} // namespace

int main() {
    try {
        return run<Scenario>();
    } catch (const std::exception& ex) {
        std::cerr << "Mission event test failed: " << ex.what() << '\n';
        return 1;
    }
}
