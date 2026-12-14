#include "navigation/NavigationRuntime.h"

#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {

constexpr double simulationStep = 0.05;
constexpr int checkpointStepLimit = 500;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

UAVSpec makeUav(int id, UAVType type, Vec2 position, Vec2 target, double commRange = 80.0) {
    UAVSpec spec;
    spec.id = id;
    spec.type = type;
    spec.position = position;
    spec.target = target;
    spec.maxSpeed = 20.0;
    spec.commRange = commRange;
    return spec;
}

template <typename Reached>
WorldSnapshot advanceUntil(NavigationRuntime& runtime, Reached reached, const char* error) {
    auto snapshot = runtime.getSnapshot();
    for (int tick = 0; tick < checkpointStepLimit && !reached(snapshot); ++tick) {
        runtime.step(simulationStep);
        snapshot = runtime.getSnapshot();
    }
    require(reached(snapshot), error);
    return snapshot;
}

void demonstratePatrolAndDelivery() {
    Scenario scenario;
    scenario.map = {120.0, 100.0, 10.0};
    scenario.base.position = {5.0, 5.0};
    const Vec2 firstPatrolPoint{25.0, 25.0};
    const Vec2 secondPatrolPoint{45.0, 25.0};
    const Vec2 deliveryPoint{45.0, 65.0};

    auto recon = makeUav(1, UAVType::Recon, {15.0, 25.0}, firstPatrolPoint);
    recon.patrolWaypoints = {firstPatrolPoint, secondPatrolPoint};
    recon.sensorDuty = 0.5;
    auto cargo = makeUav(2, UAVType::Cargo, {15.0, 65.0}, deliveryPoint);
    cargo.payloadWeightKg = 3.0;
    scenario.uavs = {recon, cargo};

    NavigationRuntime runtime(scenario);
    runtime.start();
    const auto patrol = advanceUntil(runtime, [](const WorldSnapshot& world) {
        const auto& uav = world.uavs[0];
        return uav.recon && uav.recon->patrolWaypointIndex == 1;
    }, "Recon did not advance to the second patrol point.");
    require(patrol.uavs[0].position.distanceTo(firstPatrolPoint) == 0.0,
            "Recon advanced before reaching the first patrol point.");
    std::cout << "Recon reached the first patrol point and selected the second"
              << " (sensor duty " << patrol.uavs[0].recon->sensorDuty * 100.0 << "%).\n";

    const auto delivered = advanceUntil(runtime, [](const WorldSnapshot& world) {
        const auto& uav = world.uavs[1];
        return uav.cargo && uav.cargo->delivered;
    }, "Cargo did not complete delivery.");
    const auto& deliveredCargo = delivered.uavs[1];
    require(deliveredCargo.position.distanceTo(deliveryPoint) == 0.0 &&
            deliveredCargo.cargo->payloadWeightKg == 0.0,
            "Cargo must reach the delivery point and release its payload.");
    std::cout << "Cargo delivered " << cargo.payloadWeightKg << " kg and is now unloaded.\n";

    runtime.pause();
    runtime.step(simulationStep);
    require(runtime.getSnapshot().simTimeSec == delivered.simTimeSec, "Pause advanced simulation time.");
    runtime.reset();
    const auto reset = runtime.getSnapshot();
    require(!reset.running && reset.simTimeSec == 0.0 && reset.uavs[1].cargo &&
            !reset.uavs[1].cargo->delivered && reset.uavs[1].cargo->payloadWeightKg == cargo.payloadWeightKg,
            "Reset did not restore the initial Cargo state.");
    std::cout << "Pause held simulation time and reset restored the payload.\n";
}

void demonstrateRelay() {
    Scenario scenario;
    scenario.map = {300.0, 150.0, 10.0};
    scenario.base = {{10.0, 60.0}, 75.0};
    scenario.uavs = {
        makeUav(3, UAVType::Relay, {50.0, 60.0}, {50.0, 60.0}, 85.0),
        makeUav(4, UAVType::Recon, {150.0, 60.0}, {150.0, 60.0}, 85.0)
    };

    NavigationRuntime runtime(scenario);
    runtime.start();
    runtime.step(simulationStep);
    const auto assigned = runtime.getSnapshot();
    require(assigned.uavs[0].relayAssignedUavId == 4 &&
            assigned.uavs[1].commStatus == CommStatus::Disconnected,
            "Expected an active relay assignment for the disconnected UAV.");
    const auto linked = advanceUntil(runtime, [](const WorldSnapshot& world) {
        return world.uavs[1].commStatus == CommStatus::Relayed;
    }, "Relay did not restore the connection.");
    require(linked.uavs[0].relayAssignedUavId == 4, "Relay lost its assignment.");
    std::cout << "Relay linked UAV " << *linked.uavs[0].relayAssignedUavId
              << " to base at " << linked.simTimeSec << " s.\n";
}

void demonstrateReturnAndEmergency() {
    Scenario scenario;
    scenario.map = {100.0, 100.0, 10.0};
    scenario.base.position = {15.0, 45.0};
    auto spec = makeUav(5, UAVType::Recon, {85.0, 45.0}, {85.0, 65.0});
    spec.batteryPct = 19.0;
    scenario.uavs.push_back(spec);

    NavigationRuntime runtime(scenario);
    runtime.start();
    runtime.step(simulationStep);
    const auto returning = runtime.getSnapshot().uavs.front();
    require(returning.flightMode == FlightMode::ReturningHome && returning.returnEnergy &&
            !returning.plannedPath.empty(), "Core did not install a budgeted return route.");
    std::cout << "ReturningHome: " << returning.returnEnergy->requiredWh
              << " Wh for the route, " << returning.returnEnergy->reserveWh << " Wh reserve.\n";

    const auto landed = advanceUntil(runtime, [](const WorldSnapshot& world) {
        return world.uavs.front().flightMode == FlightMode::Completed;
    }, "UAV did not complete its return.");
    const auto& parked = landed.uavs.front();
    require(parked.position.distanceTo(scenario.base.position) == 0.0 && parked.speed == 0.0,
            "The returning UAV did not stop at base.");
    std::cout << "Return completed at base with " << parked.batteryPct << "% battery.\n";

    runtime.reset();
    runtime.start();
    runtime.step(simulationStep);
    const auto beforeClosure = runtime.getSnapshot().uavs.front();
    require(beforeClosure.flightMode == FlightMode::ReturningHome && !beforeClosure.plannedPath.empty(),
            "Reset did not restore the available return.");
    runtime.addObstacle({"closed-corridor", ZoneShape::Rectangle, {45.0, 0.0}, 10.0, 100.0, 0.0});
    runtime.step(simulationStep);
    const auto stopped = runtime.getSnapshot().uavs.front();
    require(stopped.flightMode == FlightMode::Emergency && stopped.emergencyReason &&
            !stopped.emergencyReason->empty() && stopped.speed == 0.0 &&
            stopped.plannedPath.empty() && stopped.position.distanceTo(beforeClosure.position) == 0.0,
            "An unavailable return should stop the UAV with an Emergency reason.");
    std::cout << "Emergency after adding a physical obstacle: " << *stopped.emergencyReason << '\n';
}

} // namespace

int main() {
    try {
        std::cout << std::fixed << std::setprecision(3);
        demonstratePatrolAndDelivery();
        demonstrateRelay();
        demonstrateReturnAndEmergency();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Core demo failed: " << error.what() << '\n';
        return 1;
    }
}
