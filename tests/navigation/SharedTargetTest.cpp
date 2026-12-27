// Several missions ending on one point: nobody may stand still unexplained.
#include "navigation/NavigationRuntime.h"
#include "io/ScenarioLoader.h"

#include <algorithm>
#include <array>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void check(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

Scenario escort(FormationType formation) {
    const auto loaded = ScenarioLoader{}.loadFromFile(
        std::string(AEROGRID_SCENARIO_DIR) + "/formation_escort.json");
    check(loaded.ok(), "Cannot load formation_escort");
    Scenario scenario = *loaded.scenario;
    scenario.formation = formation;
    return scenario;
}

bool contains(const std::vector<int>& ids, int id) {
    return std::find(ids.begin(), ids.end(), id) != ids.end();
}

void stepChecked(NavigationRuntime& runtime, double& closest) {
    runtime.step(0.05);
    const auto world = runtime.getSnapshot();
    for (std::size_t i = 0; i < world.uavs.size(); ++i)
        for (std::size_t j = i + 1; j < world.uavs.size(); ++j)
            closest = std::min(closest,
                world.uavs[i].position.distanceTo(world.uavs[j].position));
}

void testExplainedWaitingAndRelease() {
    NavigationRuntime runtime(escort(FormationType::V));
    runtime.start();
    double closest = std::numeric_limits<double>::infinity();
    for (int tick = 0; tick < 10800; ++tick) stepChecked(runtime, closest);
    const auto before = runtime.getSnapshot();
    std::vector<double> moved(before.uavs.size(), 0.0);
    auto previous = before;
    for (int tick = 0; tick < 1200; ++tick) {
        stepChecked(runtime, closest);
        const auto world = runtime.getSnapshot();
        for (std::size_t i = 0; i < world.uavs.size(); ++i)
            moved[i] += world.uavs[i].position.distanceTo(previous.uavs[i].position);
        previous = world;
    }
    const auto waiting = runtime.waitingUavIds();
    const auto status = runtime.formationStatus();
    const auto reasons = runtime.waitingReasons();
    check(reasons.size() == waiting.size(), "Every waiting UAV needs a reason");
    for (std::size_t i = 0; i < reasons.size(); ++i)
        check(reasons[i].uavId == waiting[i] && reasons[i].occupiedByUavId != waiting[i],
              "Waiting reason does not match the waiting list");
    for (std::size_t i = 0; i < previous.uavs.size(); ++i) {
        const auto& uav = previous.uavs[i];
        if (uav.flightMode == FlightMode::Completed) continue;
        check(moved[i] > 5.0 || contains(waiting, uav.id),
              "UAV " + std::to_string(uav.id) + " stands still without a reason");
        check(!contains(waiting, uav.id) || !contains(status.members, uav.id),
              "A waiting UAV is reported as a formation member");
    }

    // Give every waiting UAV a free target: the wait must end.
    check(!waiting.empty(), "Scenario no longer exercises waiting");
    const std::array<Vec2, 5> free{{{940, 310}, {940, 480}, {820, 270}, {820, 570}, {700, 400}}};
    std::size_t next = 0;
    for (const int id : waiting) runtime.setTarget(id, free[next++]);
    for (int tick = 0; tick < 3600; ++tick) stepChecked(runtime, closest);
    for (const auto& uav : runtime.getSnapshot().uavs) {
        if (contains(waiting, uav.id))
            check(uav.flightMode == FlightMode::Completed,
                  "UAV " + std::to_string(uav.id) + " did not leave the wait");
    }
    check(closest >= 20.0, "Separation below 20");

    runtime.reset();
    check(runtime.waitingUavIds().empty(), "Reset clears waiting");
}

void testStaggeredTargets(FormationType formation) {
    NavigationRuntime runtime(escort(formation));
    runtime.start();
    const std::array<Vec2, 5> goals{{{870, 400}, {940, 310}, {940, 480}, {820, 270}, {820, 570}}};
    double closest = std::numeric_limits<double>::infinity();
    for (int tick = 0; tick < 3600; ++tick) {
        if (tick == 435)
            for (int id = 1; id <= 5; ++id)
                runtime.setTarget(id, goals[static_cast<std::size_t>(id - 1)]);
        stepChecked(runtime, closest);
    }
    for (const auto& uav : runtime.getSnapshot().uavs)
        check(uav.flightMode == FlightMode::Completed, "Staggered mission unfinished");
    check(closest >= 20.0, "Staggered targets: separation below 20");
}

} // namespace

int main() {
    try {
        testExplainedWaitingAndRelease();
        testStaggeredTargets(FormationType::V);
        testStaggeredTargets(FormationType::Circle);
        std::cout << "Shared target tests passed\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Shared target test failed: " << ex.what() << '\n';
        return 1;
    }
}
