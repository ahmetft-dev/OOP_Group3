#include "navigation/NavigationRuntime.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

UAVSpec makeUav(int id, UAVType type, Vec2 position, Vec2 target, double range = 80.0) {
    UAVSpec uav;
    uav.id = id;
    uav.type = type;
    uav.position = position;
    uav.target = target;
    uav.maxSpeed = 20.0;
    uav.commRange = range;
    uav.batteryPct = 100.0;
    return uav;
}

void testLifecycleAndReplanning() {
    Scenario scenario;
    scenario.map = {300.0, 200.0, 10.0};
    scenario.base.position = {10.0, 10.0};
    scenario.uavs.push_back(
        makeUav(1, UAVType::Recon, {20.0, 40.0}, {160.0, 40.0})
    );

    NavigationRuntime runtime(scenario);

    check(!runtime.isRunning(), "Runtime initially paused");

    runtime.start();
    runtime.step(0.05);

    const auto started = runtime.getSnapshot();

    check(started.simTimeSec > 0.0, "Simulation advances");
    check(!started.uavs[0].plannedPath.empty(), "A* route installed");

    const Vec2 initialPosition = scenario.uavs[0].position;
    Vec2 currentPosition = started.uavs[0].position;
    for (int tick = 0; tick < 20 && currentPosition.distanceTo(initialPosition) == 0.0; ++tick) {
        runtime.step(0.05);
        currentPosition = runtime.getSnapshot().uavs[0].position;
    }
    check(currentPosition.distanceTo(initialPosition) > 0.0, "UAV moves after turning toward the route");

    ZoneSpec zone;
    zone.id = "test-zone";
    zone.shape = ZoneShape::Rectangle;
    zone.position = {70.0, 30.0};
    zone.width = 20.0;
    zone.height = 30.0;

    runtime.addNoFlyZone(zone);
    runtime.step(0.05);

    const auto changed = runtime.getSnapshot();

    check(changed.mapRevision == 1, "Map revision increased");
    check(changed.noFlyZones.size() == 1, "New no-fly zone applied");
    check(!changed.uavs[0].plannedPath.empty(), "Route replanned");

    runtime.pause();

    const double pausedTime = runtime.getSnapshot().simTimeSec;
    runtime.step(0.05);

    check(runtime.getSnapshot().simTimeSec == pausedTime,
          "Paused simulation does not advance");

    bool rejected = false;

    try {
        runtime.step(-0.05);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }

    check(rejected, "Invalid time step rejected");

    runtime.reset();

    const auto reset = runtime.getSnapshot();

    check(!runtime.isRunning(), "Reset pauses simulation");
    check(reset.simTimeSec == 0.0, "Reset clears time");
    check(reset.mapRevision == 0, "Reset clears map revision");
    check(reset.noFlyZones.empty(), "Reset removes added zone");
    check(reset.uavs[0].position.distanceTo(scenario.uavs[0].position) < 1e-9,
          "Reset restores UAV position");

    runtime.start();
    runtime.step(0.05);

    check(!runtime.getSnapshot().uavs[0].plannedPath.empty(),
          "Route planning works after reset");
}

void testStraightRouteKeepsMovingBetweenGridCells() {
    Scenario scenario;
    scenario.map = {300.0, 200.0, 10.0};
    scenario.base.position = {5.0, 5.0};
    const Vec2 start{25.0, 45.0};
    const Vec2 goal{125.0, 45.0};
    scenario.uavs.push_back(makeUav(1, UAVType::Cargo, start, goal));

    NavigationRuntime runtime(scenario);
    runtime.start();
    runtime.step(0.05);
    auto uav = runtime.getSnapshot().uavs.front();
    check(uav.plannedPath.size() == 1 && uav.plannedPath.front().distanceTo(goal) == 0.0,
          "The runtime follows a single leg across a straight grid route");

    bool passedFirstCell = false;
    for (int tick = 0; tick < 200 && uav.flightMode != FlightMode::Completed; ++tick) {
        const double previousX = uav.position.x;
        runtime.step(0.05);
        uav = runtime.getSnapshot().uavs.front();
        check(uav.position.x >= previousX && uav.position.x <= goal.x && uav.position.y == start.y,
              "The UAV stays on the straight route without overshooting");
        if (previousX < 35.0 && uav.position.x >= 35.0) {
            check(uav.speed > 19.0, "The UAV crosses an intermediate cell at cruising speed");
            passedFirstCell = true;
        }
    }
    check(passedFirstCell && uav.flightMode == FlightMode::Completed &&
          uav.position.distanceTo(goal) == 0.0 && uav.speed == 0.0,
          "The UAV crosses the grid and stops at the exact goal");
}

void testLiveObstacleReplansRoute() {
    Scenario scenario;
    scenario.map = {180.0, 100.0, 10.0};
    scenario.base.position = {5.0, 5.0};
    const Vec2 goal{145.0, 55.0};
    scenario.uavs.push_back(makeUav(1, UAVType::Cargo, {25.0, 55.0}, goal));

    NavigationRuntime runtime(scenario);
    runtime.start();
    runtime.step(0.25);
    const auto before = runtime.getSnapshot();
    check(before.uavs.front().speed > 0.0 && before.uavs.front().plannedPath.size() == 1,
          "The UAV starts along a straight route before the obstacle appears");

    runtime.addObstacle({"live-wall", ZoneShape::Rectangle, {65.0, 40.0}, 30.0, 30.0, 0.0});
    const auto changed = runtime.getSnapshot();
    check(changed.running && changed.simTimeSec == before.simTimeSec && changed.mapRevision == 1 &&
          changed.obstacles.size() == 1 && changed.noFlyZones.empty() &&
          changed.uavs.front().plannedPath.empty() && changed.uavs.front().speed == before.uavs.front().speed,
          "Adding an obstacle invalidates the old route without resetting the current speed");

    runtime.step(0.05);
    auto uav = runtime.getSnapshot().uavs.front();
    check(uav.plannedPath.size() > 1 && uav.plannedPath.back().distanceTo(goal) == 0.0,
          "The runtime replans around the live wall toward the original goal");
    for (int tick = 0; tick < 300 && uav.flightMode != FlightMode::Completed; ++tick) {
        runtime.step(0.05);
        uav = runtime.getSnapshot().uavs.front();
        const Vec2 p = uav.position;
        check(p.x < 65.0 || p.x > 95.0 || p.y < 40.0 || p.y > 70.0,
              "The UAV stays outside the added obstacle");
    }
    check(uav.flightMode == FlightMode::Completed && uav.position.distanceTo(goal) == 0.0,
          "The UAV reaches the original goal after taking a detour");

    runtime.reset();
    const auto reset = runtime.getSnapshot();
    check(reset.obstacles.empty() && reset.mapRevision == 0, "Reset removes the live wall");
    runtime.start();
    runtime.step(0.05);
    check(runtime.getSnapshot().uavs.front().plannedPath.size() == 1,
          "The original straight route is restored after reset");
}

void testRelayLifecycle() {
    Scenario scenario;
    scenario.map = {300.0, 150.0, 10.0};
    scenario.base.position = {10.0, 60.0};
    scenario.base.commRange = 75.0;

    scenario.uavs = {
        makeUav(1, UAVType::Relay, {50.0, 60.0}, {50.0, 60.0}, 85.0),
        makeUav(2, UAVType::Recon, {150.0, 60.0}, {150.0, 60.0}, 85.0),
        makeUav(3, UAVType::Cargo, {25.0, 60.0}, {25.0, 60.0}, 40.0)
    };

    NavigationRuntime runtime(scenario);
    runtime.start();
    runtime.step(0.05);

    auto snapshot = runtime.getSnapshot();

    check(snapshot.uavs[0].relayAssignedUavId.has_value(),
          "Relay automatically assigned");
    check(*snapshot.uavs[0].relayAssignedUavId == 2,
          "Correct disconnected UAV assigned");

    bool connected = false;

    for (int tick = 0; tick < 400; ++tick) {
        runtime.step(0.05);
        snapshot = runtime.getSnapshot();

        if (snapshot.uavs[1].commStatus == CommStatus::Relayed) {
            connected = true;
            break;
        }
    }

    check(connected, "Relay restores communication");
    check(snapshot.uavs[0].relayAssignedUavId == 2,
          "Relay keeps assignment while needed");

    runtime.reset();

    snapshot = runtime.getSnapshot();

    check(!snapshot.uavs[0].relayAssignedUavId.has_value(),
          "Reset clears relay assignment");
    check(snapshot.uavs[1].commStatus == CommStatus::Disconnected,
          "Reset clears communication status");
}

void testReconPatrolRequestsNextNavigationRoute() {
    Scenario scenario;
    scenario.map = {100.0, 100.0, 10.0};
    scenario.base.position = {5.0, 25.0};
    const Vec2 first{25.0, 25.0};
    const Vec2 second{45.0, 25.0};
    UAVSpec spec = makeUav(1, UAVType::Recon, {15.0, 25.0}, {85.0, 85.0});
    spec.patrolWaypoints = {first, second};
    scenario.uavs.push_back(spec);

    NavigationRuntime runtime(scenario);
    runtime.start();
    runtime.step(0.05);
    const UAVSnapshot outbound = runtime.getSnapshot().uavs.front();
    check(!outbound.plannedPath.empty() && outbound.plannedPath.back().distanceTo(first) == 0.0,
          "Navigation should plan to the first patrol point.");

    runtime.step(3.0);
    const UAVSnapshot arrived = runtime.getSnapshot().uavs.front();
    check(arrived.position.distanceTo(first) == 0.0 && arrived.recon &&
          arrived.recon->patrolWaypointIndex == 1 && arrived.target.distanceTo(second) == 0.0,
          "Recon should reach the first point and select the next one.");

    runtime.step(0.05);
    const UAVSnapshot next = runtime.getSnapshot().uavs.front();
    check(!next.plannedPath.empty() && next.plannedPath.back().distanceTo(second) == 0.0,
          "Navigation should plan the next patrol leg on the next step.");
}

void testReturnRouteBecomesUnavailable() {
    Scenario scenario;
    scenario.map = {100.0, 100.0, 10.0};
    scenario.base.position = {15.0, 45.0};
    UAVSpec spec = makeUav(1, UAVType::Recon, {85.0, 45.0}, {85.0, 65.0});
    spec.batteryPct = 19.0;
    scenario.uavs.push_back(spec);

    NavigationRuntime runtime(scenario);
    runtime.start();
    runtime.step(0.05);
    const UAVSnapshot returning = runtime.getSnapshot().uavs.front();
    check(returning.flightMode == FlightMode::ReturningHome && returning.returnEnergy &&
          !returning.plannedPath.empty(), "Runtime plans and budgets an available return route");

    runtime.addNoFlyZone({"barrier", ZoneShape::Rectangle, {45.0, 0.0}, 10.0, 100.0, 0.0});
    runtime.step(0.05);
    const UAVSnapshot stopped = runtime.getSnapshot().uavs.front();
    check(stopped.flightMode == FlightMode::Emergency && stopped.emergencyReason &&
          !stopped.emergencyReason->empty() && stopped.plannedPath.empty() &&
          stopped.speed == 0.0 && stopped.position.distanceTo(returning.position) == 0.0,
          "Runtime reports an unreachable base after the map changes");
}

void testCollisionAvoidance() {
    Scenario scenario;
    scenario.map = {300.0, 200.0, 10.0};
    scenario.base.position = {10.0, 10.0};

    scenario.uavs = {
        makeUav(1, UAVType::Recon, {20.0, 60.0}, {170.0, 60.0}),
        makeUav(2, UAVType::Cargo, {35.0, 60.0}, {35.0, 60.0})
    };

    NavigationRuntime runtime(scenario);
    runtime.start();

    runtime.step(0.05);
    runtime.step(0.05);

    const auto snapshot = runtime.getSnapshot();

    check(snapshot.uavs[0].flightMode == FlightMode::Evading,
          "Runtime applies collision avoidance");
}


void testExternalCommands() {
    Scenario scenario;
    scenario.map = {300.0, 200.0, 10.0};
    scenario.base.position = {10.0, 10.0};

    scenario.uavs.push_back(
        makeUav(1, UAVType::Recon, {20.0, 40.0}, {160.0, 40.0})
    );

    NavigationRuntime runtime(scenario);

    runtime.start();
    runtime.step(0.05);

    check(!runtime.getSnapshot().uavs[0].plannedPath.empty(),
          "Initial route exists");

    runtime.setTarget(1, {180.0, 80.0});

    auto snapshot = runtime.getSnapshot();

    check(snapshot.uavs[0].target.distanceTo({180.0, 80.0}) < 1e-9,
          "GUI target command applied");

    check(snapshot.uavs[0].plannedPath.empty(),
          "Previous route invalidated");

    runtime.step(0.05);

    check(!runtime.getSnapshot().uavs[0].plannedPath.empty(),
          "New target receives a route");

    ThreatZone threat;
    threat.id = "radar-test";
    threat.center = {80.0, 60.0};
    threat.radius = 20.0;
    threat.cost = 2.0;

    runtime.addThreat(threat);

    snapshot = runtime.getSnapshot();

    check(snapshot.mapRevision == 1,
          "Threat increases map revision");

    check(snapshot.threats.size() == 1,
          "Threat stored in snapshot");

    runtime.step(0.05);

    check(!runtime.getSnapshot().uavs[0].plannedPath.empty(),
          "Route available after threat update");

    runtime.changeFormation(FormationType::V);

    check(runtime.getSnapshot().formation == FormationType::V,
          "Formation command applied");

    runtime.reset();

    snapshot = runtime.getSnapshot();

    check(snapshot.mapRevision == 0,
          "Reset restores map revision");

    check(snapshot.threats.empty(),
          "Reset removes added threat");

    check(snapshot.formation == FormationType::None,
          "Reset restores formation");

    check(snapshot.uavs[0].target.distanceTo({160.0, 40.0}) < 1e-9,
          "Reset restores original target");
}


int main() {
    try {
        testLifecycleAndReplanning();
        testStraightRouteKeepsMovingBetweenGridCells();
        testLiveObstacleReplansRoute();
        testRelayLifecycle();
        testReconPatrolRequestsNextNavigationRoute();
        testReturnRouteBecomesUnavailable();
        testCollisionAvoidance();
        testExternalCommands();

        std::cout << "NavigationRuntime tests passed\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "NavigationRuntime test failed: " << ex.what() << '\n';
        return 1;
    }
}
