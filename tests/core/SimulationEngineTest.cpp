#include "core/SimulationEngine.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool near(double a, double b) {
    return std::abs(a - b) < 1e-9;
}

template <typename Exception, typename Operation>
void expectException(Operation operation) {
    try {
        operation();
    } catch (const Exception&) {
        return;
    }
    throw std::runtime_error("The engine should have rejected the operation.");
}

UAVSpec drone(int id, UAVType type, Vec2 position) {
    UAVSpec spec;
    spec.id = id;
    spec.type = type;
    spec.position = position;
    spec.maxSpeed = 24.0;
    spec.batteryPct = 90.0;
    spec.commRange = 140.0;
    spec.target = {140.0, 100.0};
    return spec;
}

Scenario makeScenario() {
    Scenario scenario;
    scenario.map = {300.0, 200.0, 10.0};
    scenario.base = {{15.0, 15.0}, 100.0};
    scenario.uavs = {
        drone(21, UAVType::Recon, {20.0, 20.0}),
        drone(42, UAVType::Cargo, {30.0, 40.0}),
        drone(63, UAVType::Relay, {40.0, 60.0})
    };
    scenario.obstacles = {{"wall", ZoneShape::Rectangle, {70.0, 70.0}, 10.0, 15.0, 0.0}};
    scenario.radarZones = {{"radar-start", {160.0, 120.0}, 12.0, 2.0}};
    scenario.noFlyZones = {{"restricted-start", ZoneShape::Circle, {100.0, 80.0}, 0.0, 0.0, 10.0}};
    scenario.formation = FormationType::V;
    return scenario;
}

void testRunLoop() {
    SimulationEngine engine(makeScenario());
    const WorldSnapshot initial = engine.getSnapshot();
    check(!engine.isRunning() && !initial.running && initial.simTimeSec == 0.0 && initial.mapRevision == 0,
          "The engine should start paused at time and revision zero.");
    check(initial.uavs.size() == 3 && initial.uavs[0].type == UAVType::Recon &&
          initial.uavs[1].type == UAVType::Cargo && initial.uavs[2].type == UAVType::Relay,
          "The engine should instantiate the scenario UAV types in order.");
    check(initial.map.cellSize == 10.0 && initial.base.commRange == 100.0 &&
          initial.obstacles.size() == 1 && initial.threats.size() == 1 && initial.noFlyZones.size() == 1,
          "The snapshot should include the initial map, base, and zones.");

    engine.step(0.5);
    check(engine.getSnapshot().simTimeSec == 0.0 && engine.getSnapshot().uavs[0].batteryPct == 90.0,
          "Stepping a paused engine should leave time and batteries unchanged.");
    engine.start();
    engine.step(0.05);
    engine.step(0.05);
    const WorldSnapshot running = engine.getSnapshot();
    check(engine.isRunning() && running.running && near(running.simTimeSec, 0.10),
          "A running engine should accumulate both time steps.");
    for (const UAVSnapshot& uav : running.uavs) {
        check(uav.batteryPct < 90.0, "The engine should update every UAV during a running step.");
    }

    engine.pause();
    engine.step(1.0);
    check(!engine.isRunning() && near(engine.getSnapshot().simTimeSec, 0.10) &&
          engine.getSnapshot().uavs[2].batteryPct == running.uavs[2].batteryPct,
          "Pausing should freeze the current time and battery charge.");
    engine.start();
    engine.step(0.05);
    check(near(engine.getSnapshot().simTimeSec, 0.15), "Starting again should resume from the paused time.");
}

void testCommandsAndReset() {
    Scenario scenario = makeScenario();
    SimulationEngine engine(scenario);
    scenario.uavs.clear();
    scenario.radarZones.clear();

    engine.setTarget(42, {50.0, 35.0});
    engine.changeFormation(FormationType::Circle);
    check(engine.getSnapshot().mapRevision == 0, "A target or formation change should not revise the map.");
    engine.addThreat({"radar-new", {180.0, 80.0}, 8.0, 1.0});
    check(engine.getSnapshot().mapRevision == 1, "Adding a threat should increment the map revision.");
    engine.addNoFlyZone({"restricted-new", ZoneShape::Rectangle, {90.0, 40.0}, 14.0, 11.0, 0.0});
    const ZoneSpec obstacle{"obstacle-new", ZoneShape::Circle, {200.0, 40.0}, 0.0, 0.0, 8.0};
    engine.addObstacle(obstacle);
    expectException<std::invalid_argument>([&] { engine.addNoFlyZone(obstacle); });

    WorldSnapshot changed = engine.getSnapshot();
    check(changed.mapRevision == 3 && changed.threats.size() == 2 && changed.noFlyZones.size() == 2 &&
          changed.obstacles.size() == 2 && changed.obstacles.back().id == obstacle.id,
          "All three map changes should appear in distinct lists in the snapshot.");
    check(changed.formation == FormationType::Circle && changed.uavs[1].target.x == 50.0 &&
          changed.uavs[0].target.x == 140.0, "Commands should change only the selected UAV and formation.");
    changed.uavs[1].target.x = -1.0;
    changed.noFlyZones.clear();
    changed.obstacles.clear();
    const WorldSnapshot afterSnapshotEdit = engine.getSnapshot();
    check(afterSnapshotEdit.uavs[1].target.x == 50.0 && afterSnapshotEdit.noFlyZones.size() == 2 &&
          afterSnapshotEdit.obstacles.size() == 2,
          "Editing a snapshot should never change the engine.");

    engine.start();
    engine.step(36.0);
    engine.reset();
    const WorldSnapshot restored = engine.getSnapshot();
    check(!restored.running && restored.simTimeSec == 0.0 && restored.mapRevision == 0,
          "Reset should pause the engine and clear time and revision.");
    check(restored.formation == FormationType::V && restored.uavs.size() == 3 &&
          restored.uavs[1].target.x == 140.0 && near(restored.uavs[1].batteryPct, 90.0),
          "Reset should recreate the original UAVs and formation from its own scenario copy.");
    check(restored.obstacles.size() == 1 && restored.threats.size() == 1 && restored.noFlyZones.size() == 1,
          "Reset should restore the original map zones.");
}

void testInvalidInputs() {
    SimulationEngine engine(makeScenario());
    engine.start();
    const double infinity = std::numeric_limits<double>::infinity();
    expectException<std::invalid_argument>([&] { engine.step(0.0); });
    expectException<std::invalid_argument>([&] { engine.step(infinity); });
    expectException<std::out_of_range>([&] { engine.setTarget(99, {50.0, 35.0}); });
    expectException<std::invalid_argument>([&] { engine.setTarget(42, {300.0, 15.0}); });
    expectException<std::invalid_argument>([&] { engine.addThreat({"wall", {80.0, 80.0}, 10.0, 1.0}); });
    expectException<std::invalid_argument>([&] { engine.addThreat({"bad-cost", {80.0, 80.0}, 10.0, -1.0}); });
    expectException<std::invalid_argument>([&] {
        engine.addNoFlyZone({"bad-circle", ZoneShape::Circle, {80.0, 80.0}, 0.0, 0.0, -1.0});
    });
    expectException<std::invalid_argument>([&] {
        engine.addObstacle({"bad-obstacle", ZoneShape::Rectangle, {80.0, 80.0}, 0.0, 4.0, 0.0});
    });
    expectException<std::invalid_argument>([&] {
        engine.addObstacle({"radar-start", ZoneShape::Rectangle, {80.0, 80.0}, 4.0, 4.0, 0.0});
    });
    expectException<std::invalid_argument>([&] { engine.changeFormation(static_cast<FormationType>(42)); });

    const WorldSnapshot unchanged = engine.getSnapshot();
    check(unchanged.simTimeSec == 0.0 && unchanged.uavs[1].batteryPct == 90.0 &&
          unchanged.uavs[1].target.x == 140.0 && unchanged.formation == FormationType::V &&
          unchanged.mapRevision == 0 && unchanged.threats.size() == 1 && unchanged.noFlyZones.size() == 1 &&
          unchanged.obstacles.size() == 1,
          "Invalid commands should leave the simulation state unchanged.");

    Scenario duplicate = makeScenario();
    duplicate.uavs[1].id = duplicate.uavs[0].id;
    expectException<std::invalid_argument>([&] { SimulationEngine rejected(duplicate); });

    Scenario unknown = makeScenario();
    unknown.uavs[0].type = static_cast<UAVType>(42);
    expectException<std::invalid_argument>([&] { SimulationEngine rejected(unknown); });
}

void testWaypointFollowing() {
    SimulationEngine engine(makeScenario());
    engine.setTarget(21, {30.0, 30.0});
    const WorldSnapshot request = engine.getSnapshot();
    const PathResult route{true, {{20.0, 20.0}, {23.0, 20.0}, {23.0, 30.0}, {30.0, 30.0}}, {}};
    check(engine.applyPathResult(request.mapRevision, request.uavs[0], route), "The current route should apply.");
    check(engine.getSnapshot().uavs[0].plannedPath.size() == 3,
          "The starting point should be omitted from the remaining waypoints.");

    engine.start();
    engine.step(1.2);
    const UAVSnapshot moving = engine.getSnapshot().uavs[0];
    check(near(moving.position.x, 23.0) && moving.position.y > 20.0 && moving.position.y < 30.0 &&
          moving.speed > 0.0 && moving.speed <= moving.maxSpeed,
          "A single step should reach the first waypoint, turn, and use the remaining time on the next leg.");
    check(moving.plannedPath.size() == 2 && moving.flightMode == FlightMode::FollowingRoute,
          "The snapshot should include only the two remaining waypoints.");
    check(!engine.applyPathResult(request.mapRevision, request.uavs[0], route),
          "A route planned from a position the UAV has already left should be rejected.");

    engine.pause();
    engine.step(1.0);
    check(engine.getSnapshot().uavs[0].position.distanceTo(moving.position) == 0.0,
          "Pausing should freeze route progress.");

    engine.start();
    engine.step(2.0);
    const WorldSnapshot completed = engine.getSnapshot();
    const UAVSnapshot& arrived = completed.uavs[0];
    check(near(arrived.position.x, 30.0) && near(arrived.position.y, 30.0) && arrived.speed == 0.0 &&
          arrived.plannedPath.empty() && arrived.flightMode == FlightMode::Completed,
          "The UAV should stop at the goal and mark the route complete.");
    check(near(arrived.batteryPct, 90.0 - completed.simTimeSec / 36.0),
          "Traversing several waypoints should charge only for the elapsed simulation time.");

    const WorldSnapshot alreadyAtGoal = engine.getSnapshot();
    check(engine.applyPathResult(alreadyAtGoal.mapRevision, alreadyAtGoal.uavs[0], {true, {{30.0, 30.0}}, {}}) &&
          engine.getSnapshot().uavs[0].flightMode == FlightMode::Completed,
          "A one-point path should complete immediately when the UAV is already at the goal.");
}

void testRouteInvalidation() {
    SimulationEngine engine(makeScenario());
    engine.setTarget(21, {60.0, 20.0});
    WorldSnapshot request = engine.getSnapshot();
    const PathResult firstRoute{true, {{20.0, 20.0}, {60.0, 20.0}}, {}};
    check(engine.applyPathResult(request.mapRevision, request.uavs[0], firstRoute), "The first route should apply.");

    const PathResult malformed{true, {{20.0, 20.0}, {300.0, 20.0}, {60.0, 20.0}}, {}};
    expectException<std::invalid_argument>([&] { engine.applyPathResult(request.mapRevision, request.uavs[0], malformed); });
    check(engine.getSnapshot().uavs[0].plannedPath.size() == 1,
          "An out-of-bounds route should be rejected before replacing the current route.");

    engine.start();
    engine.step(0.25);
    request = engine.getSnapshot();
    const double stoppedX = request.uavs[0].position.x;
    engine.setTarget(21, {65.0, 20.0});
    check(!engine.applyPathResult(request.mapRevision, request.uavs[0], {false, {}, "No path"}),
          "A late failure for the previous target should be ignored.");
    engine.step(0.25);
    check(engine.getSnapshot().uavs[0].position.x == stoppedX && engine.getSnapshot().uavs[0].speed == 0.0,
          "Changing the target should stop motion along the old route.");

    request = engine.getSnapshot();
    const PathResult replacement{true, {request.uavs[0].position, request.uavs[0].target}, {}};
    check(engine.applyPathResult(request.mapRevision, request.uavs[0], replacement), "A replacement route should apply.");
    check(engine.applyPathResult(request.mapRevision, request.uavs[0], {false, {}, "No path"}) &&
          engine.getSnapshot().uavs[0].plannedPath.empty(), "A current path failure should clear the route.");

    check(engine.applyPathResult(request.mapRevision, request.uavs[0], replacement), "The current route should reapply.");
    engine.addNoFlyZone({"new-zone", ZoneShape::Circle, {55.0, 20.0}, 0.0, 0.0, 4.0});
    check(!engine.applyPathResult(request.mapRevision, request.uavs[0], replacement),
          "Navigation results from the previous map revision should no longer apply.");
    engine.step(0.25);
    const UAVSnapshot stopped = engine.getSnapshot().uavs[0];
    check(stopped.position.x == stoppedX && stopped.speed == 0.0 && stopped.plannedPath.empty(),
          "A map change should stop motion along the invalidated route.");
}

void testInsufficientReturnEnergy() {
    Scenario scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.uavs[0].batteryPct = 0.005;
    scenario.base.position = {60.0, 20.0};
    SimulationEngine engine(scenario, [](const WorldSnapshot&, const UAVSnapshot& request) {
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.start();
    engine.step(1.0);
    const UAVSnapshot stopped = engine.getSnapshot().uavs[0];
    check(stopped.position.distanceTo(scenario.uavs[0].position) == 0.0 &&
          near(stopped.batteryPct, 0.005) && stopped.speed == 0.0 && stopped.plannedPath.empty() &&
          stopped.flightMode == FlightMode::Emergency && stopped.emergencyReason &&
          stopped.emergencyReason->find("Insufficient battery energy") != std::string::npos,
          "A UAV without enough energy for its return route should enter Emergency before it moves.");
}

void testEmergencyRemainsStopped() {
    Scenario scenario = makeScenario();
    scenario.uavs[0].batteryPct = 0.0;
    SimulationEngine engine(scenario);
    engine.start();
    engine.step(0.05, {{21, {24.0, 0.0}, false}});
    const UAVSnapshot initial = engine.getSnapshot().uavs[0];
    check(initial.flightMode == FlightMode::Emergency && initial.speed == 0.0 && initial.emergencyReason,
          "A UAV with no charge should enter Emergency and ignore steering.");

    const WorldSnapshot world = engine.getSnapshot();
    check(!engine.applyPathResult(world.mapRevision, world.uavs[0], {true, {initial.position, initial.target}, {}}),
          "An Emergency UAV should reject a route result.");
    expectException<std::logic_error>([&] { engine.setTarget(21, {30, 35}); });
    engine.step(0.05, {{21, {24.0, 0.0}, true}});
    const UAVSnapshot stopped = engine.getSnapshot().uavs[0];
    check(stopped.flightMode == FlightMode::Emergency && stopped.speed == 0.0 &&
          stopped.position.distanceTo(initial.position) == 0.0,
          "An Emergency UAV should remain stopped after a route result and avoidance command.");
}

void testLowBatteryReturnDuringMission() {
    Scenario scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.base.position = {15.0, 20.0};
    scenario.uavs[0].batteryPct = 20.30;
    scenario.uavs[0].target.y = 20.0;
    int returnRequests = 0;
    SimulationEngine engine(scenario, [&](const WorldSnapshot& world, const UAVSnapshot& request) {
        if (request.id == 21 && request.flightMode == FlightMode::ReturningHome) {
            ++returnRequests;
            check(request.target.x == world.base.position.x && request.target.y == world.base.position.y,
                  "The planner should receive the base as the return target.");
        }
        return PathResult{true, {request.position, request.target}, {}};
    });

    engine.start();
    engine.step(0.05);
    UAVSnapshot diverted = engine.getSnapshot().uavs[0];
    check(diverted.flightMode == FlightMode::FollowingRoute && diverted.position.x > 20.0,
          "The UAV should start its mission while it has energy for both the return and reserve.");
    for (int tick = 0; tick < 80 && diverted.flightMode == FlightMode::FollowingRoute; ++tick) {
        engine.step(0.25);
        diverted = engine.getSnapshot().uavs[0];
    }
    check(diverted.batteryPct > 20.0 && diverted.position.x > 20.0 &&
          diverted.flightMode == FlightMode::ReturningHome &&
          diverted.target.distanceTo(scenario.base.position) == 0.0,
          "Reaching the route-aware threshold should order a return while the reserve is still available.");
    expectException<std::logic_error>([&] { engine.setTarget(21, {140.0, 100.0}); });

    engine.step(0.05);
    const UAVSnapshot plannedReturn = engine.getSnapshot().uavs[0];
    check(plannedReturn.flightMode == FlightMode::ReturningHome && !plannedReturn.plannedPath.empty(),
          "The UAV should install a route to the base.");
    const int plannedReturnRequests = returnRequests;
    engine.step(2.0);
    const UAVSnapshot inbound = engine.getSnapshot().uavs[0];
    check(returnRequests == plannedReturnRequests && inbound.position.x < diverted.position.x &&
          inbound.flightMode == FlightMode::ReturningHome,
          "The UAV should follow its base route in ReturningHome mode.");
    engine.step(5000.0);
    const UAVSnapshot landed = engine.getSnapshot().uavs[0];
    check(landed.position.x == scenario.base.position.x && landed.position.y == scenario.base.position.y &&
          landed.speed == 0.0 && landed.flightMode == FlightMode::Completed && landed.batteryPct > 0.0,
          "A UAV that arrives within the step should consume power only until landing.");
    engine.addNoFlyZone({"far-zone", ZoneShape::Circle, {250.0, 20.0}, 0.0, 0.0, 5.0});
    engine.step(1.0);
    check(returnRequests == plannedReturnRequests && engine.getSnapshot().uavs[0].batteryPct == landed.batteryPct,
          "Later steps should keep the landed UAV parked and should not request another route for it.");

    engine.reset();
    const UAVSnapshot restored = engine.getSnapshot().uavs[0];
    check(restored.position.x == 20.0 && restored.target.x == 140.0 && near(restored.batteryPct, 20.30) &&
          !restored.returnEnergy && !restored.emergencyReason,
          "Reset should restore the original mission and charge.");
}

void testReturnBudgetUsesRoute() {
    Scenario scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.base.position = {40.0, 20.0};
    scenario.uavs[0].target.y = 20.0;
    scenario.uavs[0].batteryPct = 22.0;
    scenario.uavs[0].maxSpeed = 1.0;
    scenario.uavs[0].maxAcceleration = 1.0;

    const auto plan = [](const UAVSnapshot& request, bool detour) {
        if (detour && request.flightMode == FlightMode::ReturningHome) {
            return PathResult{true, {request.position, {20.0, 50.0}, {40.0, 50.0}, request.target}, {}};
        }
        return PathResult{true, {request.position, request.target}, {}};
    };
    int directReturnRequests = 0;
    SimulationEngine direct(scenario, [&](const WorldSnapshot&, const UAVSnapshot& request) {
        if (request.flightMode == FlightMode::ReturningHome) {
            ++directReturnRequests;
        }
        return plan(request, false);
    });
    SimulationEngine detour(scenario, [&](const WorldSnapshot&, const UAVSnapshot& request) {
        return plan(request, true);
    });
    direct.start();
    detour.start();
    direct.step(0.05);
    detour.step(0.05);

    const UAVSnapshot shortRoute = direct.getSnapshot().uavs[0];
    const UAVSnapshot longRoute = detour.getSnapshot().uavs[0];
    check(shortRoute.flightMode == FlightMode::FollowingRoute && shortRoute.returnEnergy &&
          shortRoute.returnEnergy->requiredWh + shortRoute.returnEnergy->reserveWh < 22.0,
          "The short return route should leave enough energy for the mission to continue.");
    check(longRoute.flightMode == FlightMode::ReturningHome && longRoute.returnEnergy &&
          longRoute.returnEnergy->requiredWh + longRoute.returnEnergy->reserveWh > 22.0 &&
          longRoute.batteryPct > 20.0 && near(longRoute.returnEnergy->reserveWh, 20.0),
          "A detour should raise the required energy enough to trigger an earlier return.");
    direct.step(0.05);
    check(directReturnRequests == 1,
          "A small movement with the same map and a clear connection should reuse the return assessment.");
}

void testReturnCornerMatchesEnergyEstimate() {
    const Vec2 corner{24.0, 20.0};
    for (const bool blockedArc : {false, true}) {
        Scenario scenario = makeScenario();
        scenario.uavs.resize(1);
        scenario.base.position = {24.0, 21.0};
        auto& spec = scenario.uavs.front();
        spec.batteryPct = 20.0;
        spec.maxSpeed = 3.0;
        spec.maxAcceleration = 4.0;
        spec.maxTurnRateRadPerSec = 1.5;
        if (blockedArc) {
            scenario.obstacles.push_back({"inside-corner", ZoneShape::Rectangle,
                                          {23.5, 20.001}, 0.499, 0.499, 0.0});
        }
        SimulationEngine engine(scenario, [corner](const WorldSnapshot&, const UAVSnapshot& request) {
            check(request.flightMode == FlightMode::ReturningHome, "The battery should order a return");
            return PathResult{true, {request.position, {23.5, 20.0}, corner, request.target}, {}};
        });
        engine.start();
        auto current = engine.getSnapshot().uavs.front();
        bool roundedCorner = false;
        bool stoppedAtCorner = false;
        for (int tick = 0; tick < 600 && current.flightMode != FlightMode::Completed; ++tick) {
            engine.step(0.025);
            current = engine.getSnapshot().uavs.front();
            if (current.position.y > corner.y + 1e-9 && current.position.x < corner.x - 1e-9) {
                check(current.speed > 0.0, "The UAV should stay in motion while rounding the return corner");
                roundedCorner = true;
            }
            if (current.position.distanceTo(corner) == 0.0 && current.speed == 0.0) {
                stoppedAtCorner = true;
            }
        }
        check(roundedCorner != blockedArc && stoppedAtCorner == blockedArc &&
              current.flightMode == FlightMode::Completed && current.speed == 0.0 &&
              current.position.distanceTo(scenario.base.position) == 0.0,
              "Return routes should round clear short corners and stop only where necessary");
        check(current.returnEnergy && near(current.returnEnergy->reserveWh, 20.0) &&
              std::abs(current.returnEnergy->requiredWh - (spec.batteryPct - current.batteryPct)) < 1e-8,
              "The energy estimate should match the flown return even when the arc is blocked");
    }
}

void testReturnThresholdCrossedDuringStep() {
    Scenario scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.base.position = {40.0, 20.0};
    scenario.uavs[0].target.y = 20.0;
    scenario.uavs[0].batteryPct = 20.59;
    scenario.uavs[0].maxSpeed = 1.0;
    scenario.uavs[0].maxAcceleration = 1.0;

    int returnRequests = 0;
    SimulationEngine engine(scenario, [&](const WorldSnapshot&, const UAVSnapshot& request) {
        if (request.flightMode == FlightMode::ReturningHome) {
            ++returnRequests;
        }
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.start();
    engine.step(0.5);

    const UAVSnapshot returning = engine.getSnapshot().uavs[0];
    check(near(returning.position.x, 20.125) && returning.batteryPct > 20.0 &&
          returning.flightMode == FlightMode::ReturningHome &&
          returning.target.distanceTo(scenario.base.position) == 0.0 && returning.returnEnergy &&
          near(returning.returnEnergy->requiredWh, 20.875 / 36.0) && returnRequests == 1,
          "Crossing the adaptive threshold during movement should immediately latch the return using the cached route.");
}

void testReturnArrivesOnLastEnergy() {
    Scenario scenario = makeScenario();
    // This route takes 36 seconds at speed 1 with one second each for acceleration and braking.
    scenario.base.position = {55.0, 20.0};
    scenario.uavs[0].batteryPct = 1.0;
    scenario.uavs[0].maxSpeed = 1.0;
    scenario.uavs[0].maxAcceleration = 1.0;
    for (const bool splitSteps : {false, true}) {
        SimulationEngine engine(scenario, [](const WorldSnapshot&, const UAVSnapshot& request) {
            return PathResult{true, {request.position, request.target}, {}};
        });
        engine.start();
        const int stepCount = splitSteps ? 36 : 1;
        for (int tick = 0; tick < stepCount; ++tick) {
            engine.step(splitSteps ? 1.0 : 40.0);
        }
        const UAVSnapshot arrived = engine.getSnapshot().uavs[0];
        check(arrived.position.distanceTo(scenario.base.position) == 0.0 && near(arrived.batteryPct, 0.0) &&
              arrived.speed == 0.0 && arrived.flightMode == FlightMode::Completed,
              splitSteps ? "A return using its last available charge should land over multiple steps." :
                  "Reaching the base on the last available energy should complete the return.");

        engine.step(0.05, {{21, {24.0, 0.0}, true}});
        check(engine.getSnapshot().uavs[0].flightMode == FlightMode::Completed,
              "A parked UAV should remain completed after depleting its battery at base.");
        expectException<std::logic_error>([&] { engine.setTarget(21, {70.0, 20.0}); });
    }
}

void testReturnWithoutPlanner() {
    Scenario scenario = makeScenario();
    scenario.uavs[0].batteryPct = 20.0;
    scenario.base.position = {40.0, 20.0};
    SimulationEngine engine(scenario);
    engine.start();
    engine.step(0.05);
    const WorldSnapshot request = engine.getSnapshot();
    const UAVSnapshot& waiting = request.uavs[0];
    check(waiting.flightMode == FlightMode::ReturningHome && waiting.position.x == 20.0 &&
          waiting.target.x == scenario.base.position.x && waiting.speed == 0.0 && !waiting.emergencyReason,
          "An initial charge at the threshold should request a return without moving off route.");
    engine.step(0.05, {{21, {24.0, 0.0}, true}});
    const UAVSnapshot stillWaiting = engine.getSnapshot().uavs[0];
    check(stillWaiting.flightMode == FlightMode::ReturningHome &&
          stillWaiting.position.distanceTo(waiting.position) == 0.0 && stillWaiting.speed == 0.0,
          "A steering command should not take over a return that is waiting for a route.");

    check(engine.applyPathResult(request.mapRevision, waiting, {true, {waiting.position, waiting.target}, {}}),
          "A route supplied later should still be accepted.");
    const auto estimate = engine.getSnapshot().uavs[0].returnEnergy;
    // The simulated Recon draws 100 W. The aligned leg covers 20 units and
    // the acceleration and braking add one speed/acceleration interval.
    const double travelSeconds = 20.0 / 24.0 + 24.0 / 60.0;
    check(estimate && near(estimate->requiredWh, travelSeconds / 36.0) && near(estimate->reserveWh, 20.0),
          "An external return route should publish its kinematic energy estimate and reserve.");
    engine.step(0.05);
    check(engine.getSnapshot().uavs[0].position.x > 20.0, "The UAV should begin moving when a path is supplied.");

    engine.reset();
    engine.start();
    engine.step(0.05);
    const auto pending = engine.getSnapshot();
    const PathResult failure{false, {}, "Base unreachable"};
    check(!engine.applyPathResult(pending.mapRevision - 1, pending.uavs[0], failure) &&
          !engine.getSnapshot().uavs[0].emergencyReason,
          "A stale failure result should leave the pending return unchanged.");
    check(engine.applyPathResult(pending.mapRevision, pending.uavs[0], failure),
          "A current failure should be applied to the awaiting return.");
    const UAVSnapshot emergency = engine.getSnapshot().uavs[0];
    check(emergency.flightMode == FlightMode::Emergency && emergency.emergencyReason == failure.reason &&
          emergency.speed == 0.0 && emergency.plannedPath.empty(),
          "An explicit external route failure should stop the UAV and report the supplied reason.");
}

void testReturnReplanFailure() {
    Scenario scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.uavs[0].batteryPct = 20.0;
    scenario.base.position = {60.0, 20.0};
    const PathResult blocked{false, {}, "No route after map change"};
    int returnRequests = 0;
    SimulationEngine engine(scenario, [&](const WorldSnapshot& world, const UAVSnapshot& request) {
        check(request.flightMode == FlightMode::ReturningHome, "The planner should receive a return request.");
        ++returnRequests;
        if (world.mapRevision != 0) {
            return blocked;
        }
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.start();
    engine.step(0.05);
    const UAVSnapshot returning = engine.getSnapshot().uavs[0];
    check(returnRequests == 1 && returning.flightMode == FlightMode::ReturningHome &&
          !returning.plannedPath.empty(), "A valid route should start the return.");

    engine.addNoFlyZone({"return-barrier", ZoneShape::Rectangle, {30.0, 0.0}, 10.0, 200.0, 0.0});
    engine.step(0.05);
    const UAVSnapshot emergency = engine.getSnapshot().uavs[0];
    check(returnRequests == 2 && emergency.flightMode == FlightMode::Emergency &&
          emergency.emergencyReason == blocked.reason && emergency.plannedPath.empty() && emergency.speed == 0.0 &&
          emergency.position.distanceTo(returning.position) == 0.0 && !emergency.returnEnergy,
          "An unavailable replacement route should stop the return and publish the planner's reason.");
    engine.step(0.05);
    check(returnRequests == 2 && engine.getSnapshot().uavs[0].emergencyReason == blocked.reason,
          "An Emergency UAV should keep its reason without retrying the failed route.");
}

void testAutomaticPathRequests() {
    std::vector<int> requestedIds;
    std::vector<int> revisions;
    std::vector<double> times;
    Scenario scenario = makeScenario();
    scenario.uavs[0].target.y = scenario.uavs[0].position.y;
    SimulationEngine engine(scenario, [&](const WorldSnapshot& world, const UAVSnapshot& request) {
        if (request.flightMode == FlightMode::ReturningHome) {
            return request.id == 63 ? PathResult{false, {}, "No available base route"} :
                PathResult{true, {request.position, request.target}, {}};
        }
        requestedIds.push_back(request.id);
        revisions.push_back(world.mapRevision);
        times.push_back(world.simTimeSec);
        if (request.id == 63) {
            return PathResult{false, {}, "No route in test scenario"};
        }
        return PathResult{true, {request.position, request.target}, {}};
    });

    engine.step(0.05);
    check(requestedIds.empty(), "A paused engine should not request routes.");
    engine.start();
    engine.step(0.05);
    check(requestedIds == std::vector<int>{21, 42, 63} && times == std::vector<double>{0.0, 0.0, 0.0},
          "All initial requests should share the state before the first update.");
    const WorldSnapshot moving = engine.getSnapshot();
    check(moving.uavs[0].position.x > 20.0 && moving.uavs[2].position.x == 40.0 &&
          moving.uavs[2].flightMode == FlightMode::Idle && !moving.uavs[2].emergencyReason,
          "A failed assessment alone should not order a healthy UAV to return.");

    engine.setTarget(21, moving.uavs[0].target);
    engine.changeFormation(FormationType::Circle);
    engine.step(0.05);
    check(requestedIds.size() == 3, "A routine update, unchanged target, or formation change should not request paths.");
    engine.setTarget(42, {90.0, 35.0});
    engine.step(0.05);
    check(requestedIds.size() == 4 && requestedIds.back() == 42 && revisions.back() == 0,
          "A new target should request only the affected UAV's path.");

    engine.addNoFlyZone({"new-zone", ZoneShape::Circle, {250.0, 20.0}, 0.0, 0.0, 5.0});
    engine.step(0.05);
    check(requestedIds.size() == 7 && requestedIds.back() == 63 &&
          revisions[4] == 1 && revisions[5] == 1 && revisions[6] == 1,
          "A map edit should request routes for all UAVs using the same new revision.");

    engine.reset();
    engine.start();
    engine.step(0.05);
    check(requestedIds.size() == 10 && revisions.back() == 0 && times.back() == 0.0,
          "Reset should request the initial routes on the original map.");
}

void testInvalidPlannerBatch() {
    bool failBatch = true;
    int calls = 0;
    Scenario scenario = makeScenario();
    scenario.uavs[0].batteryPct = 20.0;
    scenario.base.position = {40.0, 20.0};
    SimulationEngine engine(scenario, [&](const WorldSnapshot&, const UAVSnapshot& request) {
        if (request.id != 21 && request.flightMode == FlightMode::ReturningHome) {
            return PathResult{true, {request.position, request.target}, {}};
        }
        ++calls;
        if (failBatch && request.id == 21) {
            return PathResult{false, {}, "Unreachable base"};
        }
        if (failBatch && request.id == 42) {
            return PathResult{true, {}, {}};
        }
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.start();
    expectException<std::invalid_argument>([&] { engine.step(0.05); });
    WorldSnapshot unchanged = engine.getSnapshot();
    check(calls == 2 && unchanged.simTimeSec == 0.0 && unchanged.uavs[0].plannedPath.empty() &&
          unchanged.uavs[0].target.x == 140.0 && unchanged.uavs[0].flightMode == FlightMode::Idle &&
          !unchanged.uavs[0].emergencyReason && !unchanged.uavs[0].returnEnergy,
          "A malformed result should leave routes, targets, return estimates, and time untouched.");

    failBatch = false;
    engine.step(0.05);
    check(calls == 5 && engine.getSnapshot().uavs[0].position.x > 20.0,
          "A corrected provider should receive all pending requests on the next step.");
}

void testCommunicationUpdates() {
    Scenario scenario = makeScenario();
    scenario.uavs[1].batteryPct = 20.0;
    SimulationEngine engine(scenario);
    engine.start();
    engine.step(0.05);
    const WorldSnapshot before = engine.getSnapshot();
    check(before.uavs[0].commStatus == CommStatus::Disconnected &&
          before.uavs[1].flightMode == FlightMode::ReturningHome,
          "The fixture should contain a disconnected UAV and a low-battery return.");

    engine.applyCommStatusUpdates({{42, CommStatus::Relayed}, {21, CommStatus::Connected}});
    const WorldSnapshot updated = engine.getSnapshot();
    check(updated.uavs[0].commStatus == CommStatus::Connected &&
          updated.uavs[1].commStatus == CommStatus::Relayed &&
          updated.uavs[2].commStatus == CommStatus::Disconnected,
          "Updates should match by ID and preserve omitted UAVs.");
    check(updated.uavs[1].flightMode == FlightMode::ReturningHome &&
          updated.uavs[1].target.x == before.uavs[1].target.x && updated.simTimeSec == before.simTimeSec,
          "Changing communication status should not change the flight, target, or clock.");
    check(before.uavs[0].commStatus == CommStatus::Disconnected, "Older snapshots should remain unchanged.");

    expectException<std::out_of_range>([&] {
        engine.applyCommStatusUpdates({{21, CommStatus::Disconnected}, {99, CommStatus::Relayed}});
    });
    expectException<std::invalid_argument>([&] {
        engine.applyCommStatusUpdates({{21, CommStatus::Disconnected}, {21, CommStatus::Relayed}});
    });
    expectException<std::invalid_argument>([&] {
        engine.applyCommStatusUpdates({{21, CommStatus::Disconnected}, {42, static_cast<CommStatus>(42)}});
    });
    engine.applyCommStatusUpdates({});
    const WorldSnapshot preserved = engine.getSnapshot();
    check(preserved.uavs[0].commStatus == CommStatus::Connected &&
          preserved.uavs[1].commStatus == CommStatus::Relayed,
          "Invalid or empty batches should leave prior statuses untouched.");

    engine.applyCommStatusUpdates({{21, CommStatus::Disconnected}});
    check(engine.getSnapshot().uavs[0].commStatus == CommStatus::Disconnected,
          "A later update should report loss of connection.");
    engine.reset();
    for (const UAVSnapshot& uav : engine.getSnapshot().uavs) {
        check(uav.commStatus == CommStatus::Disconnected, "Reset should clear communication updates.");
    }
}

void testRelayAssignments() {
    std::vector<Vec2> relayRequests;
    SimulationEngine engine(makeScenario(), [&](const WorldSnapshot&, const UAVSnapshot& request) {
        if (request.id == 63 && request.flightMode != FlightMode::ReturningHome) {
            relayRequests.push_back(request.target);
            if (request.target.x == 120.0 && request.target.y == 100.0) {
                // The direct segment to the manual target cuts across the wall.
                return PathResult{true, {request.position, {120.0, 60.0}, request.target}, {}};
            }
        }
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.setTarget(63, {110.0, 60.0});
    engine.start();
    engine.step(0.05);
    const auto before = engine.getSnapshot().uavs[2];
    check(relayRequests.size() == 1 && before.speed > 0.0,
          "The Relay should start by following its mission route.");

    engine.applyRelayAssignments({{63, 21, Vec2{80.0, 60.0}}});
    const WorldSnapshot assigned = engine.getSnapshot();
    check(assigned.uavs[2].relayAssignedUavId == 21 && assigned.uavs[2].target.x == 80.0 &&
          assigned.uavs[2].plannedPath.empty() &&
          near(assigned.uavs[2].speed, before.speed),
          "An aligned Relay should preserve its speed while steering waits for the new route.");
    check(assigned.uavs[0].target.x == 140.0 && assigned.uavs[0].commStatus == CommStatus::Disconnected &&
          assigned.mapRevision == 0, "The assignment should not change the client UAV or the map.");
    engine.step(0.05);
    const auto steered = engine.getSnapshot().uavs[2];
    check(relayRequests.size() == 2 && relayRequests.back().x == 80.0 &&
          !steered.plannedPath.empty() && steered.plannedPath.back().x == 80.0 &&
          steered.position.x > before.position.x,
          "The next step should use the route validated at assignment time.");

    engine.applyRelayAssignments({{63, 21, Vec2{80.0, 60.0}}});
    engine.step(0.05);
    check(relayRequests.size() == 2, "A repeated assignment should not request another route.");

    engine.applyRelayAssignments({{63, 42, Vec2{90.0, 60.0}}});
    check(engine.getSnapshot().uavs[2].relayAssignedUavId == 42,
          "Replacing the assignment should publish the new served UAV.");
    engine.applyRelayAssignments({{63, std::nullopt, std::nullopt}});
    const UAVSnapshot cancelled = engine.getSnapshot().uavs[2];
    check(!cancelled.relayAssignedUavId && cancelled.target.x == 110.0,
          "Cancellation should restore the original mission target after reassignment.");
    engine.step(0.05);
    check(relayRequests.size() == 4 && relayRequests.back().x == 110.0,
          "The restored mission target should receive a new route.");

    engine.applyRelayAssignments({{63, 21, Vec2{80.0, 60.0}}});
    engine.setTarget(63, {120.0, 100.0});
    engine.applyRelayAssignments({{63, std::nullopt, std::nullopt}});
    const UAVSnapshot manual = engine.getSnapshot().uavs[2];
    check(!manual.relayAssignedUavId && manual.target.x == 120.0,
          "A later cancellation should not undo a manual target that replaced an assignment.");

    engine.applyRelayAssignments({{63, 21, Vec2{80.0, 60.0}}});
    engine.reset();
    const UAVSnapshot reset = engine.getSnapshot().uavs[2];
    check(!reset.relayAssignedUavId && reset.target.x == 140.0, "Reset should restore the scenario mission.");
}

void testRelayReorientsBeforeTakingReplacementRoute() {
    for (const bool sameHeading : {false, true}) {
        SimulationEngine engine(makeScenario(), [](const WorldSnapshot&, const UAVSnapshot& request) {
            return PathResult{true, {request.position, request.target}, {}};
        });
        engine.setTarget(63, {110.0, 60.0});
        engine.start();
        engine.step(0.2);
        const auto moving = engine.getSnapshot().uavs[2];
        check(moving.speed > 0.0, "The Relay should be moving before it receives a replacement route.");
        const Vec2 target = sameHeading ? moving.position + Vec2{0.01, 0.0} : Vec2{35.0, 60.0};
        engine.applyRelayAssignments({{63, 21, target}});
        const auto awaiting = engine.getSnapshot().uavs[2];
        check(awaiting.plannedPath.empty() && near(awaiting.speed, moving.speed) &&
              awaiting.position.distanceTo(moving.position) == 0.0,
              "Staging a validated route must not change the physical state between ticks.");

        engine.step(0.1);
        const auto current = engine.getSnapshot().uavs[2];
        if (sameHeading) {
            check(current.flightMode == FlightMode::Completed && current.position.distanceTo(target) == 0.0,
                  "A short replacement route should reach the target without overshooting.");
        } else {
            check(near(current.speed, moving.speed - 6.0) && current.position.x > moving.position.x,
                  "A reversing Relay should brake before turning.");
            auto previous = current;
            for (int i = 0; i < 100 && previous.flightMode != FlightMode::Completed; ++i) {
                engine.step(0.05);
                const auto next = engine.getSnapshot().uavs[2];
                check(std::abs(previous.speed - next.speed) <= 3.0 + 1e-8,
                      "A reversing Relay must respect the acceleration limit.");
                previous = next;
            }
            check(previous.flightMode == FlightMode::Completed && previous.position.distanceTo(target) == 0.0,
                  "A reversing Relay should finish the validated route.");
        }
    }
}

void testShortRelayApproach() {
    // First-leg distances at assignment time, before the first braking step.
    struct Approach {
        double speed;
        double room;
        bool cancel;
        bool steering;
    };
    const Approach approaches[] = {
        {40.0, 4.7476, false, false},
        {34.7883, 8.0613, false, false},
        {29.5021, 6.2176, true, false},
        {19.6619, 2.1861, true, true},
    };
    for (const auto& approach : approaches) {
        for (double dt : {0.05, 0.025}) {
            auto scenario = makeScenario();
            auto& spec = scenario.uavs[2];
            spec.maxSpeed = approach.speed;
            const Vec2 cruiseGoal{200.0, 60.0};
            const Vec2 replacement{160.0, 20.0};
            spec.target = approach.cancel ? replacement : cruiseGoal;
            Vec2 corner{};
            SimulationEngine engine(scenario, [&](const WorldSnapshot&, const UAVSnapshot& request) {
                if (request.id == spec.id && request.target.distanceTo(replacement) == 0.0 &&
                    request.position.x < corner.x) {
                    return PathResult{true, {request.position, corner, replacement}, {}};
                }
                return PathResult{true, {request.position, request.target}, {}};
            });
            if (approach.cancel) {
                engine.applyRelayAssignments({{63, 21, cruiseGoal}});
            }
            engine.start();
            engine.step(1.0);
            auto previous = engine.getSnapshot().uavs[2];
            check(near(previous.speed, approach.speed), "The relay should start its handoff at cruise speed.");
            corner = previous.position + Vec2{approach.room, 0.0};
            if (approach.cancel) {
                engine.applyRelayAssignments({{63, std::nullopt, std::nullopt}});
            } else {
                engine.applyRelayAssignments({{63, 21, replacement}});
            }
            const auto staged = engine.getSnapshot().uavs[2];
            check(staged.target.distanceTo(replacement) == 0.0 && staged.plannedPath.empty() &&
                  near(staged.speed, previous.speed) && !staged.routeIssue,
                  "A safe replacement should be staged without moving or changing speed.");
            for (int i = 0; i < 400 && previous.flightMode != FlightMode::Completed; ++i) {
                if (approach.steering && i > 0 && i * dt < 0.15) {
                    engine.step(dt, {{63, {6.3, 0.0}, false}});
                } else {
                    engine.step(dt);
                }
                const auto next = engine.getSnapshot().uavs[2];
                check(std::abs(next.speed - previous.speed) <= spec.maxAcceleration * dt + 1e-7,
                      "A short relay approach must not force a speed reset at the first corner.");
                check(std::abs(std::remainder(next.headingRad - previous.headingRad, 2 * std::acos(-1.0))) <=
                      spec.maxTurnRateRadPerSec * dt + 1e-7, "The relay must respect the turn rate.");
                previous = next;
            }
            check(previous.flightMode == FlightMode::Completed && previous.speed == 0.0 &&
                  previous.position.distanceTo(replacement) == 0.0,
                  "The relay must still complete the assignment or restored mission.");
        }
    }
}

void testRejectedRelayProjection() {
    for (bool blocked : {false, true}) {
        auto scenario = makeScenario();
        const Vec2 original{145.0, 20.0};
        const Vec2 relayGoal{180.0, 60.0};
        scenario.uavs[2].target = original;
        Vec2 corner{};
        SimulationEngine engine(scenario, [&](const WorldSnapshot&, const UAVSnapshot& request) {
            if (request.id == 63 && request.target.distanceTo(original) == 0.0) {
                if (request.position.x < corner.x) {
                    return PathResult{true, {request.position, corner, original}, {}};
                }
                if (blocked) {
                    return PathResult{true, {request.position, {100.0, 80.0}, original}, {}};
                }
                return PathResult{false, {}, "No route from the projected start."};
            }
            return PathResult{true, {request.position, request.target}, {}};
        });
        engine.applyRelayAssignments({{63, 21, relayGoal}});
        engine.start();
        engine.step(1.0);
        const auto before = engine.getSnapshot().uavs[2];
        corner = before.position + Vec2{1.0, 0.0};
        engine.applyRelayAssignments({{63, std::nullopt, std::nullopt}});
        const auto after = engine.getSnapshot().uavs[2];
        check(after.routeIssue && after.relayAssignedUavId == 21 && near(after.speed, before.speed) &&
              after.target.distanceTo(relayGoal) == 0.0 && !after.plannedPath.empty(),
              "A failed or obstructed projection must preserve the active relay assignment.");
        engine.step(0.05);
        const auto next = engine.getSnapshot().uavs[2];
        check(next.position.x > before.position.x && near(next.speed, before.speed) && !next.plannedPath.empty() &&
              next.plannedPath.back().distanceTo(relayGoal) == 0.0,
              "A rejected route must not be installed on the next step.");
    }
}

void testBlockedRelayRejoin() {
    auto scenario = makeScenario();
    // Clear from the current position, blocked from the end of a braking run.
    scenario.obstacles.push_back({"join", ZoneShape::Circle, {49.6, 45.0}, 0, 0, 0.5});
    SimulationEngine engine(scenario, [](const WorldSnapshot&, const UAVSnapshot& request) {
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.setTarget(63, {110.0, 60.0});
    engine.start();
    engine.step(0.5);
    const auto before = engine.getSnapshot().uavs[2];
    engine.applyRelayAssignments({{63, 21, Vec2{before.position.x, 30.0}}});
    const auto after = engine.getSnapshot().uavs[2];
    check(after.routeIssue && !after.relayAssignedUavId && near(before.speed, after.speed) &&
          before.target.distanceTo(after.target) == 0.0 && !after.plannedPath.empty(),
          "A blocked rejoin must leave the previous mission intact.");
    const PathResult external{true, {before.position, {before.position.x, 30.0}, before.target}, {}};
    check(!engine.applyPathResult(0, before, external) &&
          engine.getSnapshot().uavs[2].routeIssue == "Cannot brake and join the replacement route safely.",
          "An external replan must check the connection from the braking point too.");
}

void testBrakingAfterRouteLoss() {
    auto scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.uavs[0].target = {140.0, 20.0};
    SimulationEngine engine(scenario, [](const WorldSnapshot& world, const UAVSnapshot& request) {
        if (world.mapRevision && request.flightMode != FlightMode::ReturningHome) {
            return PathResult{false, {}, "Goal blocked"};
        }
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.start();
    engine.step(1.0);
    auto previous = engine.getSnapshot().uavs.front();
    const double stopX = previous.position.x + previous.speed * previous.speed / 120.0;
    engine.addNoFlyZone({"closed", ZoneShape::Circle, scenario.uavs[0].target, 0, 0, 3.0});
    for (int i = 0; i < 10; ++i) {
        engine.step(0.05);
        const auto u = engine.getSnapshot().uavs.front();
        check(u.routeIssue && u.plannedPath.empty() && previous.speed - u.speed <= 3.0 + 1e-7,
              "Losing the route with room to brake should not force an instant stop.");
        previous = u;
    }
    check(near(previous.position.x, stopX) && previous.speed == 0.0,
          "A lost route must result in a controlled stop.");
}

void testMovingRetargetAndLanding() {
    const auto direct = [](const WorldSnapshot&, const UAVSnapshot& request) {
        return PathResult{true, {request.position, request.target}, {}};
    };
    auto scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.uavs.front().target = {130.0, 20.0};
    SimulationEngine engine(scenario, direct);
    engine.start();
    engine.step(1.0);
    const auto cruise = engine.getSnapshot().uavs.front();
    engine.setTarget(21, {44.0, 110.0});
    check(near(engine.getSnapshot().uavs.front().speed, cruise.speed),
          "A target update between steps cannot change speed.");
    engine.step(0.05);
    auto previous = engine.getSnapshot().uavs.front();
    check(previous.speed >= cruise.speed - 3.0 && previous.position.x > cruise.position.x,
          "Retargeting must allow enough room to brake on the old heading.");
    for (int i = 0; i < 150 && previous.flightMode != FlightMode::Completed; ++i) {
        engine.step(0.05);
        const auto next = engine.getSnapshot().uavs.front();
        check(std::abs(next.speed - previous.speed) <= 3.0 + 1e-7,
              "The transition should stay inside the acceleration limit.");
        previous = next;
    }
    check(previous.position.distanceTo({44.0, 110.0}) == 0.0 && previous.speed == 0.0,
          "Retargeting must end at the requested goal.");

    scenario = makeScenario();
    scenario.uavs.resize(2);
    scenario.base.position = {60.0, 20.0};
    scenario.uavs[1].position = {100.0, 20.0};
    for (auto& spec : scenario.uavs) spec.batteryPct = 18.0;
    SimulationEngine returning(scenario, direct);
    returning.start();
    bool firstDown = false;
    for (int i = 0; i < 150; ++i) {
        returning.step(0.05);
        const auto fleet = returning.getSnapshot().uavs;
        firstDown |= fleet[0].landedAtBase && !fleet[1].landedAtBase;
        if (!fleet[0].landedAtBase) {
            check(fleet[1].position.distanceTo({100.0, 20.0}) == 0.0 && fleet[1].batteryPct < 18.0 &&
                  fleet[1].routeIssue && fleet[0].position.distanceTo(fleet[1].position) >= 20.0,
                  "The second return must wait safely and pay its hover energy.");
        }
        for (const auto& u : fleet) {
            check(u.landedAtBase == (u.flightMode == FlightMode::Completed &&
                  u.position.distanceTo(scenario.base.position) == 0.0),
                  "Only a finished return should be marked landed.");
        }
    }
    const auto landed = returning.getSnapshot().uavs;
    check(firstDown && landed[0].landedAtBase && landed[1].landedAtBase,
          "Both returns should complete and be distinguishable from airborne traffic.");
    returning.step(1.0);
    check(near(returning.getSnapshot().uavs[1].batteryPct, landed[1].batteryPct),
          "A landed UAV should stop drawing power.");
    returning.reset();
    check(!returning.getSnapshot().uavs.front().landedAtBase, "Reset clears the landing flag.");

    scenario.uavs[1].batteryPct = 0.14;
    SimulationEngine tight(scenario, direct);
    tight.start();
    tight.step(0.05);
    check(tight.getSnapshot().uavs[1].routeIssue.has_value(), "The second UAV should initially have enough energy.");
    tight.step(0.4);
    const auto waiting = tight.getSnapshot().uavs[1];
    check(waiting.flightMode == FlightMode::Emergency && !waiting.landedAtBase &&
          waiting.emergencyReason && waiting.emergencyReason->find("waiting") != std::string::npos,
          "A waiting UAV must not exhaust its return budget silently.");
}

void testMapChangeInvalidatesStagedRelayPath() {
    Scenario scenario = makeScenario();
    int assignmentsPlanned = 0;
    const Vec2 target{90.0, 60.0};
    SimulationEngine engine(scenario, [&](const WorldSnapshot& world, const UAVSnapshot& request) {
        if (request.id == 63 && request.target.distanceTo(target) == 0.0) {
            ++assignmentsPlanned;
            if (world.mapRevision != 0) {
                return PathResult{true, {request.position, {45.0, 45.0}, {70.0, 45.0}, target}, {}};
            }
        }
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.applyRelayAssignments({{63, 21, target}});
    check(assignmentsPlanned == 1 && engine.getSnapshot().uavs[2].plannedPath.empty(),
          "The original relay path should be validated and staged.");
    engine.addObstacle({"late-relay-obstacle", ZoneShape::Rectangle, {50.0, 58.0}, 10.0, 4.0, 0.0});
    engine.start();
    engine.step(0.05);
    const auto relay = engine.getSnapshot().uavs[2];
    check(assignmentsPlanned == 2 && !relay.plannedPath.empty() &&
          relay.plannedPath.front().distanceTo({45.0, 45.0}) == 0.0,
          "A map change should discard the staged relay path and validate a new route.");
}

void testUnreachableRelayAssignmentKeepsMission() {
    SimulationEngine engine(makeScenario(), [](const WorldSnapshot&, const UAVSnapshot& request) {
        if (request.id == 63 && request.target.x == 80.0) {
            return PathResult{false, {}, "No relay route"};
        }
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.setTarget(63, {120.0, 60.0});
    engine.start();
    engine.step(0.05);
    const auto before = engine.getSnapshot().uavs[2];
    check(before.speed > 0.0 && !before.plannedPath.empty(), "The Relay should have a running mission.");

    for (const Vec2 target : {Vec2{80.0, 60.0}, Vec2{100.0, 90.0}}) {
        engine.applyRelayAssignments({{63, 21, target}});
        const auto rejected = engine.getSnapshot().uavs[2];
        check(!rejected.relayAssignedUavId && rejected.target.distanceTo(before.target) == 0.0 &&
              near(rejected.speed, before.speed) && !rejected.plannedPath.empty() && rejected.routeIssue,
              "Failed and physically blocked relay routes should leave the current mission moving.");
    }
    engine.step(0.05);
    check(engine.getSnapshot().uavs[2].position.x > before.position.x,
          "The Relay should keep following its original route after rejection.");
}

void testInvalidRelayAssignments() {
    SimulationEngine engine(makeScenario());
    const RelayAssignment valid{63, 21, Vec2{80.0, 60.0}};
    expectException<std::out_of_range>([&] {
        engine.applyRelayAssignments({valid, {99, 21, Vec2{80.0, 60.0}}});
    });
    expectException<std::out_of_range>([&] { engine.applyRelayAssignments({{63, 99, Vec2{80.0, 60.0}}}); });
    expectException<std::invalid_argument>([&] { engine.applyRelayAssignments({{21, 42, Vec2{80.0, 60.0}}}); });
    expectException<std::invalid_argument>([&] { engine.applyRelayAssignments({valid, valid}); });
    expectException<std::invalid_argument>([&] { engine.applyRelayAssignments({{63, 21, std::nullopt}}); });
    expectException<std::invalid_argument>([&] { engine.applyRelayAssignments({{63, 63, Vec2{80.0, 60.0}}}); });
    expectException<std::invalid_argument>([&] { engine.applyRelayAssignments({{63, 21, Vec2{300.0, 60.0}}}); });
    const UAVSnapshot preserved = engine.getSnapshot().uavs[2];
    check(!preserved.relayAssignedUavId && preserved.target.x == 140.0,
          "A batch with an invalid entry should not change a Relay target or assignment.");
}

void testLowBatteryCancelsRelayAssignment() {
    Scenario scenario = makeScenario();
    scenario.uavs[2].batteryPct = 20.01;
    SimulationEngine engine(scenario);
    const RelayAssignment assignment{63, 21, Vec2{80.0, 60.0}};
    engine.applyRelayAssignments({assignment});
    engine.start();
    engine.step(1.0);
    const UAVSnapshot returning = engine.getSnapshot().uavs[2];
    check(!returning.relayAssignedUavId && returning.flightMode == FlightMode::ReturningHome &&
          returning.target.x == scenario.base.position.x, "Returning home should cancel the Relay assignment.");
    expectException<std::logic_error>([&] { engine.applyRelayAssignments({assignment}); });
    engine.applyRelayAssignments({{63, std::nullopt, std::nullopt}});
    check(engine.getSnapshot().uavs[2].target.x == scenario.base.position.x,
          "Assignment updates should not override the low-battery return target.");
}

void testSteeringCommands() {
    SimulationEngine engine(makeScenario());
    engine.setTarget(21, {60.0, 20.0});
    const WorldSnapshot request = engine.getSnapshot();
    check(engine.applyPathResult(request.mapRevision, request.uavs[0], {true, {{20.0, 20.0}, {60.0, 20.0}}, {}}),
          "The UAV should have a route before the steering command.");
    engine.applyCommStatusUpdates({{21, CommStatus::Connected}});
    engine.step(0.25, {{21, {0.0, 100.0}, true}});
    check(engine.getSnapshot().uavs[0].position.y == 20.0, "A paused engine should not apply steering.");
    engine.start();
    engine.step(0.25, {{21, {0.0, 100.0}, true}});

    const UAVSnapshot evading = engine.getSnapshot().uavs[0];
    check(evading.position.x > 20.0 && evading.position.y > 20.0 &&
          near(evading.position.distanceTo({20.0, 20.0}), 1.875) &&
          near(evading.headingRad, std::acos(-1.0) / 4.0) && near(evading.speed, 15.0),
          "The command should turn and accelerate the UAV only as far as the step allows.");
    check(evading.flightMode == FlightMode::Evading && evading.commStatus == CommStatus::Connected &&
          evading.target.x == 60.0 && evading.plannedPath.size() == 1,
          "Avoidance should preserve the route, target, and communication status.");
    engine.step(1.5);
    const UAVSnapshot resumed = engine.getSnapshot().uavs[0];
    check(resumed.position.distanceTo(resumed.target) < evading.position.distanceTo(evading.target) &&
          resumed.flightMode == FlightMode::FollowingRoute,
          "The UAV should resume the planned route when the command expires.");

    engine.step(0.25, {{42, {10.0, 0.0}, false}});
    const Vec2 commanded = engine.getSnapshot().uavs[1].position;
    engine.step(0.25);
    check(near(commanded.x, 30.0 + 5.0 / 3.0) && near(commanded.y, 40.0) &&
          engine.getSnapshot().uavs[1].position.distanceTo(commanded) == 0.0 &&
          engine.getSnapshot().uavs[1].speed == 0.0, "An unassigned UAV should not keep moving after its command expires.");
}

void testIdleAndCompletedFlightModes() {
    SimulationEngine engine(makeScenario());
    engine.start();
    const SteeringCommand avoidance{21, {12.0, 0.0}, true};
    engine.step(0.05, {avoidance});
    const UAVSnapshot evading = engine.getSnapshot().uavs[0];
    check(evading.flightMode == FlightMode::Evading && evading.speed > 0.0 && evading.plannedPath.empty(),
          "Avoidance can temporarily move an idle UAV without creating a route.");

    engine.step(0.05);
    const UAVSnapshot idle = engine.getSnapshot().uavs[0];
    check(idle.flightMode == FlightMode::Idle && idle.speed == 0.0 &&
          idle.position.distanceTo(evading.position) == 0.0,
          "An idle UAV should stop and leave avoidance when the steering command expires.");

    engine.setTarget(21, idle.position);
    const WorldSnapshot request = engine.getSnapshot();
    check(engine.applyPathResult(request.mapRevision, request.uavs[0], {true, {idle.position}, {}}),
          "A route at the current position should complete immediately.");
    engine.step(0.05, {avoidance});
    const UAVSnapshot completed = engine.getSnapshot().uavs[0];
    check(completed.flightMode == FlightMode::Completed && completed.speed == 0.0 &&
          completed.position.distanceTo(idle.position) == 0.0,
          "A completed route should stay parked even if avoidance requests movement.");

    engine.setTarget(21, {30.0, 20.0});
    check(engine.getSnapshot().uavs[0].flightMode == FlightMode::Idle,
          "A new mission target should return a completed UAV to idle while it awaits a route.");
    engine.step(0.05, {avoidance});
    check(engine.getSnapshot().uavs[0].flightMode == FlightMode::Evading,
          "A retargeted UAV should accept steering again.");
}

void testMovementConstraints() {
    Scenario scenario = makeScenario();
    scenario.noFlyZones.push_back({"near-circle", ZoneShape::Circle, {20.0, 36.0}, 0.0, 0.0, 3.0});
    SimulationEngine engine(scenario);
    engine.start();
    engine.addObstacle({"near-wall", ZoneShape::Rectangle, {34.0, 18.0}, 4.0, 4.0, 0.0});
    for (const Vec2 requested : {Vec2{-24.0, 0.0}, Vec2{24.0, 0.0}, Vec2{0.0, 24.0}}) {
        engine.step(1.25, {{21, requested, false}});
        const UAVSnapshot stopped = engine.getSnapshot().uavs[0];
        check(stopped.position.x == 20.0 && stopped.position.y == 20.0 && stopped.speed == 0.0,
              "The map edge, rectangle, and circle should reject crossing movements.");
    }

    engine.setTarget(21, {44.0, 20.0});
    WorldSnapshot request = engine.getSnapshot();
    check(engine.applyPathResult(request.mapRevision, request.uavs[0], {true, {{20.0, 20.0}, {44.0, 20.0}}, {}}),
          "The waypoint fixture should request a segment across the rectangle.");
    engine.step(2.0);
    const UAVSnapshot blocked = engine.getSnapshot().uavs[0];
    check(blocked.position.x < 34.0 && blocked.speed == 0.0 && !blocked.plannedPath.empty(),
          "Waypoint movement should stop before crossing a blocked segment.");

    SimulationEngine approach(makeScenario());
    approach.setTarget(21, {24.0, 20.0});
    request = approach.getSnapshot();
    check(approach.applyPathResult(request.mapRevision, request.uavs[0], {true, {{20.0, 20.0}, {24.0, 20.0}}, {}}),
          "The short unobstructed route should apply.");
    approach.start();
    approach.step(1.0, {{21, {24.0, 0.0}, false}});
    const UAVSnapshot arrived = approach.getSnapshot().uavs[0];
    check(arrived.position.x == 24.0 && arrived.speed == 0.0 && arrived.flightMode == FlightMode::Completed,
          "Normal steering should stop at a reached waypoint instead of overshooting the target.");
}

void testTurnAwayFromBoundary() {
    Scenario scenario = makeScenario();
    const Vec2 start{0.01, 20.0};
    scenario.uavs[0].position = start;
    SimulationEngine engine(scenario);
    engine.start();

    engine.step(1.0, {{21, {-24.0, 0.0}, false}});
    const UAVSnapshot facingEdge = engine.getSnapshot().uavs[0];
    check(facingEdge.position.distanceTo(start) == 0.0 && facingEdge.speed == 0.0 &&
          near(std::abs(facingEdge.headingRad), std::acos(-1.0)),
          "A blocked movement should stop translation while allowing the turn.");

    const SteeringCommand away{21, {24.0, 0.0}, false};
    engine.step(0.05, {away});
    const UAVSnapshot turning = engine.getSnapshot().uavs[0];
    check(turning.position.distanceTo(start) == 0.0 && turning.speed == 0.0 &&
          std::abs(turning.headingRad) < std::abs(facingEdge.headingRad),
          "A blocked heading should continue rotating toward the safe direction in place.");

    for (int tick = 0; tick < 12; ++tick) {
        engine.step(0.05, {away});
    }
    const UAVSnapshot clear = engine.getSnapshot().uavs[0];
    check(clear.position.x > start.x && clear.speed > 0.0,
          "After turning far enough, the UAV should move away from the boundary.");
}

void testBrakingBeforeObstacle() {
    Scenario scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.obstacles.push_back({"braking-wall", ZoneShape::Rectangle, {36.0, 18.0}, 3.0, 4.0, 0.0});
    SimulationEngine engine(scenario);
    engine.start();
    auto previous = engine.getSnapshot().uavs.front();
    bool slowedBeforeWall = false;
    constexpr double dt = 0.05;
    for (int tick = 0; tick < 60; ++tick) {
        engine.step(dt, {{21, {24.0, 0.0}, false}});
        const auto current = engine.getSnapshot().uavs.front();
        check(current.position.x < 36.0, "Braking should never cross a physical obstacle.");
        check(previous.speed - current.speed <= scenario.uavs.front().maxAcceleration * dt + 1e-8,
              "A previously visible obstacle should allow braking within the acceleration limit.");
        if (current.speed > 0.01 && previous.speed - current.speed > 0.01 &&
            current.position.x > previous.position.x) {
            slowedBeforeWall = true;
        }
        previous = current;
    }
    check(slowedBeforeWall && previous.speed < 0.01,
          "A moving UAV should decelerate before stopping at the obstacle.");
}

void testRouteBrakingAfterDeviation() {
    auto scenario = makeScenario();
    scenario.uavs.resize(1);
    auto& spec = scenario.uavs.front();
    scenario.map = {1000.0, 800.0, 10.0};
    const Vec2 goal{650.0, 270.0};
    spec.position = {780.0, 270.0 + 130.0 * std::tan(0.719103792)};
    spec.target = goal;
    spec.maxSpeed = 42.0;
    scenario.obstacles.push_back({"escort", ZoneShape::Circle, {690.0, 340.0}, 0, 0, 48.0});
    SimulationEngine engine(scenario);
    auto previous = engine.getSnapshot().uavs.front();
    engine.applyPathResult(0, previous, {true, {spec.position, goal}, {}});
    engine.start();
    bool reported = false;
    for (int i = 0; i < 100; ++i) {
        engine.step(0.05);
        const auto u = engine.getSnapshot().uavs.front();
        check(previous.speed - u.speed <= 3.0 + 1e-7, "A visible circle requires early braking on a route.");
        check(u.position.distanceTo({690.0, 340.0}) > 48.0, "Never enter the obstacle.");
        reported |= u.routeIssue.has_value();
        previous = u;
    }
    check(reported && previous.speed == 0.0, "A blocked route must stop and report the obstruction.");
}

void testRepeatedBlockReportsAndReplans() {
    Scenario scenario = makeScenario();
    scenario.uavs.resize(1);
    scenario.uavs.front().target = {44.0, 20.0};
    scenario.obstacles.push_back({"blocked-route", ZoneShape::Rectangle, {30.0, 18.0}, 6.0, 4.0, 0.0});
    int missionRequests = 0;
    SimulationEngine engine(scenario, [&](const WorldSnapshot&, const UAVSnapshot& request) {
        if (request.flightMode == FlightMode::ReturningHome || ++missionRequests == 1) {
            return PathResult{true, {request.position, request.target}, {}};
        }
        if (missionRequests == 2) {
            return PathResult{false, {}, "No replacement route yet"};
        }
        return PathResult{true, {request.position, {26.0, 12.0}, {38.0, 12.0}, request.target}, {}};
    });
    engine.start();
    bool reportedBlock = false;
    bool keptRouteAfterFailedRetry = false;
    auto current = engine.getSnapshot().uavs.front();
    for (int tick = 0; tick < 200 && current.flightMode != FlightMode::Completed; ++tick) {
        engine.step(0.05);
        current = engine.getSnapshot().uavs.front();
        reportedBlock |= current.routeIssue == "Movement blocked by a physical obstacle.";
        if (missionRequests == 2) {
            keptRouteAfterFailedRetry = !current.plannedPath.empty();
        }
    }
    check(reportedBlock && keptRouteAfterFailedRetry && missionRequests == 3 &&
          current.flightMode == FlightMode::Completed &&
          !current.routeIssue && current.position.distanceTo(scenario.uavs.front().target) == 0.0,
          "A repeatedly rejected move should report its reason and replan around the obstacle.");
}

void testSteeringValidationAndReturnPriority() {
    Scenario scenario = makeScenario();
    scenario.uavs[0].batteryPct = 19.0;
    scenario.base.position = {40.0, 20.0};
    SimulationEngine engine(scenario, [](const WorldSnapshot&, const UAVSnapshot& request) {
        return PathResult{true, {request.position, request.target}, {}};
    });
    engine.start();
    const SteeringCommand valid{42, {10.0, 0.0}, false};
    expectException<std::out_of_range>([&] { engine.step(0.05, {valid, {99, {10.0, 0.0}, false}}); });
    expectException<std::invalid_argument>([&] { engine.step(0.05, {valid, valid}); });
    const double infinity = std::numeric_limits<double>::infinity();
    expectException<std::invalid_argument>([&] { engine.step(0.05, {valid, {21, {infinity, 0.0}, false}}); });
    const WorldSnapshot unchanged = engine.getSnapshot();
    check(unchanged.simTimeSec == 0.0 && unchanged.uavs[0].target.x == 140.0 && unchanged.uavs[1].position.x == 30.0,
          "A rejected batch should not update positions, time, or targets.");

    engine.step(0.05, {{21, {-24.0, 0.0}, true}});
    const UAVSnapshot returning = engine.getSnapshot().uavs[0];
    check(returning.flightMode == FlightMode::ReturningHome && returning.position.x > 20.0 &&
          returning.target.x == scenario.base.position.x, "An external command should not override a battery return.");
}

Scenario cargoScenario() {
    Scenario scenario;
    scenario.map = {200.0, 100.0, 10.0};
    scenario.base.position = {10.0, 20.0};
    auto spec = drone(21, UAVType::Cargo, {30.0, 20.0});
    spec.target = {65.0, 20.0};
    spec.maxSpeed = 1.0;
    spec.maxAcceleration = 1.0;
    spec.batteryPct = 100.0;
    spec.payloadWeightKg = 3.0;
    scenario.uavs.push_back(spec);
    return scenario;
}

PathResult directRoute(const WorldSnapshot&, const UAVSnapshot& request) {
    return {true, {request.position, request.target}, {}};
}

void testCargoDeliveryAndUnloadedReturnEstimate() {
    const Scenario scenario = cargoScenario();
    SimulationEngine engine(scenario, directRoute);
    engine.setTarget(21, {64.0, 20.0});
    check(engine.getSnapshot().uavs.front().cargo->deliveryPoint.x == 64.0,
          "Retargeting a pending Cargo mission should change the delivery point.");
    engine.setTarget(21, scenario.uavs.front().target);
    engine.start();
    engine.step(40.0);

    const UAVSnapshot delivered = engine.getSnapshot().uavs.front();
    const double usedWh = (36.0 * 300.0 + 4.0 * 240.0) / 3600.0;
    check(delivered.cargo && delivered.cargo->delivered && delivered.cargo->payloadWeightKg == 0.0 &&
          delivered.position.distanceTo(delivered.cargo->deliveryPoint) == 0.0 &&
          delivered.flightMode == FlightMode::Completed &&
          near(delivered.batteryPct, 100.0 - usedWh / 160.0 * 100.0),
          "Cargo should release its payload once at the drop-off point and switch to empty power.");

    engine.step(0.05);
    const UAVSnapshot unloaded = engine.getSnapshot().uavs.front();
    check(unloaded.returnEnergy && near(unloaded.returnEnergy->requiredWh, 57.0 * 240.0 / 3600.0),
          "The return estimate after delivery should use empty power.");
    engine.setTarget(21, {70.0, 20.0});
    const UAVSnapshot retargeted = engine.getSnapshot().uavs.front();
    check(retargeted.cargo && retargeted.cargo->delivered && retargeted.cargo->deliveryPoint.x == 65.0,
          "A later target should preserve the completed delivery.");

    engine.reset();
    const UAVSnapshot reset = engine.getSnapshot().uavs.front();
    check(reset.cargo && !reset.cargo->delivered && reset.cargo->payloadWeightKg == 3.0,
          "Reset should restore the scenario's original payload.");
}

void testCargoPayloadAffectsReturnDecision() {
    Scenario loadedScenario = cargoScenario();
    loadedScenario.uavs.front().batteryPct = 20.95;
    Scenario emptyScenario = loadedScenario;
    emptyScenario.uavs.front().payloadWeightKg = 0.0;
    SimulationEngine loadedEngine(loadedScenario, directRoute);
    SimulationEngine emptyEngine(emptyScenario, directRoute);
    loadedEngine.start();
    emptyEngine.start();
    loadedEngine.step(0.05);
    emptyEngine.step(0.05);
    const UAVSnapshot loaded = loadedEngine.getSnapshot().uavs.front();
    const UAVSnapshot empty = emptyEngine.getSnapshot().uavs.front();
    const double loadedReturnWh = 22.0 * 300.0 / 3600.0;
    check(loaded.returnEnergy && empty.returnEnergy &&
          near(loaded.returnEnergy->requiredWh, loadedReturnWh) &&
          loaded.returnEnergy->requiredWh > empty.returnEnergy->requiredWh &&
          loaded.returnEnergy->reserveWh == empty.returnEnergy->reserveWh &&
          loaded.flightMode == FlightMode::ReturningHome && empty.flightMode == FlightMode::FollowingRoute,
          "The same charge should trigger an earlier return when carrying cargo.");

    loadedEngine.step(22.0);
    const UAVSnapshot returned = loadedEngine.getSnapshot().uavs.front();
    check(returned.flightMode == FlightMode::Completed && returned.cargo && !returned.cargo->delivered &&
          returned.cargo->payloadWeightKg == 3.0 && returned.cargo->deliveryPoint.x == 65.0 &&
          near(returned.batteryPct, 20.95 - loadedReturnWh / 160.0 * 100.0),
          "Returning home should keep an undelivered payload and use the loaded estimate's energy.");

    loadedScenario.uavs.front().batteryPct = 1.0;
    SimulationEngine insufficient(loadedScenario, directRoute);
    insufficient.start();
    insufficient.step(0.05);
    const UAVSnapshot emergency = insufficient.getSnapshot().uavs.front();
    check(emergency.flightMode == FlightMode::Emergency && emergency.returnEnergy &&
          near(emergency.returnEnergy->requiredWh, loadedReturnWh) && emergency.cargo &&
          emergency.cargo->payloadWeightKg == 3.0 && !emergency.cargo->delivered,
          "A return that requires more energy with cargo than the battery holds should enter Emergency.");
}

void testReconPatrolSequence() {
    Scenario scenario;
    scenario.map = {100.0, 100.0, 10.0};
    scenario.base.position = {10.0, 20.0};
    const Vec2 first{24.0, 20.0};
    const Vec2 second{28.0, 20.0};
    const Vec2 third{28.0, 24.0};
    auto spec = drone(21, UAVType::Recon, {20.0, 20.0});
    spec.target = {80.0, 80.0};
    spec.patrolWaypoints = {first, first, second, third};
    scenario.uavs.push_back(spec);

    std::vector<Vec2> requests;
    SimulationEngine engine(scenario, [&requests](const WorldSnapshot& world, const UAVSnapshot& request) {
        if (request.flightMode != FlightMode::ReturningHome) {
            requests.push_back(request.target);
        }
        return directRoute(world, request);
    });
    const UAVSnapshot initial = engine.getSnapshot().uavs.front();
    check(initial.recon && initial.recon->patrolWaypointIndex == 0 && initial.target.distanceTo(first) == 0.0,
          "Recon should start with the first configured patrol point.");

    engine.start();
    const std::vector<Vec2> visits{first, second, third, first};
    const std::vector<std::size_t> nextIndices{2, 3, 0, 2};
    for (std::size_t i = 0; i < visits.size(); ++i) {
        engine.step(3.0);
        const UAVSnapshot visited = engine.getSnapshot().uavs.front();
        check(requests.size() == i + 1 && requests.back().distanceTo(visits[i]) == 0.0 &&
              visited.position.distanceTo(visits[i]) == 0.0 && visited.recon &&
              visited.recon->patrolWaypointIndex == nextIndices[i] &&
              visited.target.distanceTo(spec.patrolWaypoints[nextIndices[i]]) == 0.0,
              "Recon should request one route per distinct point, visit in order, and wrap to the start.");
    }

    engine.setTarget(21, {24.0, 24.0});
    engine.step(3.0);
    const UAVSnapshot retargeted = engine.getSnapshot().uavs.front();
    check(retargeted.recon && !retargeted.recon->patrolWaypointIndex &&
          retargeted.flightMode == FlightMode::Completed && retargeted.position.distanceTo({24.0, 24.0}) == 0.0,
          "A manual target should replace the automatic patrol.");
    engine.reset();
    check(engine.getSnapshot().uavs.front().recon->patrolWaypointIndex == 0,
          "Reset should restore the patrol from its first point.");

    scenario.uavs.front().patrolWaypoints = {first};
    SimulationEngine singlePoint(scenario, directRoute);
    singlePoint.start();
    singlePoint.step(3.0);
    singlePoint.step(3.0);
    const UAVSnapshot held = singlePoint.getSnapshot().uavs.front();
    check(held.flightMode == FlightMode::Completed && held.position.distanceTo(first) == 0.0,
          "A single-point patrol should hold at the point after arrival.");

    scenario.uavs.front().patrolWaypoints = {{-1.0, 20.0}};
    expectException<std::invalid_argument>([&] { SimulationEngine invalid(scenario); });
}

void testReconSensorDutyAffectsReturn() {
    Scenario activeScenario;
    activeScenario.map = {100.0, 100.0, 10.0};
    activeScenario.base.position = {10.0, 20.0};
    auto spec = drone(21, UAVType::Recon, {30.0, 20.0});
    spec.maxSpeed = 1.0;
    spec.maxAcceleration = 1.0;
    spec.batteryPct = 20.7;
    spec.target = {50.0, 20.0};
    spec.patrolWaypoints = {{50.0, 20.0}, {60.0, 20.0}};
    spec.sensorDuty = 1.0;
    activeScenario.uavs.push_back(spec);
    Scenario idleScenario = activeScenario;
    idleScenario.uavs.front().sensorDuty = 0.0;

    SimulationEngine activeEngine(activeScenario, directRoute);
    SimulationEngine idleEngine(idleScenario, directRoute);
    activeEngine.start();
    idleEngine.start();
    activeEngine.step(0.05);
    idleEngine.step(0.05);
    const UAVSnapshot active = activeEngine.getSnapshot().uavs.front();
    const UAVSnapshot idle = idleEngine.getSnapshot().uavs.front();
    const double activeReturnWh = 22.0 * 140.0 / 3600.0;
    check(active.returnEnergy && near(active.returnEnergy->requiredWh, activeReturnWh) &&
          idle.returnEnergy && active.returnEnergy->requiredWh > idle.returnEnergy->requiredWh &&
          active.returnEnergy->reserveWh == idle.returnEnergy->reserveWh &&
          active.flightMode == FlightMode::ReturningHome && idle.flightMode == FlightMode::FollowingRoute &&
          active.recon && active.recon->sensorDuty == 1.0 && !active.recon->patrolWaypointIndex,
          "Sensor power should increase return energy and trigger an earlier return from patrol.");

    activeEngine.step(22.0);
    const UAVSnapshot returned = activeEngine.getSnapshot().uavs.front();
    check(returned.flightMode == FlightMode::Completed &&
          returned.position.distanceTo(activeScenario.base.position) == 0.0 &&
          near(returned.batteryPct, 20.7 - activeReturnWh),
          "The actual return should use the estimated sensor-inclusive energy and end at base.");
}

Scenario relayEnergyScenario() {
    Scenario scenario;
    scenario.map = {100.0, 100.0, 10.0};
    scenario.base.position = {10.0, 20.0};
    auto relay = drone(63, UAVType::Relay, {30.0, 20.0});
    relay.target = relay.position;
    relay.maxSpeed = 1.0;
    relay.maxAcceleration = 1.0;
    relay.batteryPct = 100.0;
    auto client = drone(21, UAVType::Recon, {70.0, 20.0});
    client.target = client.position;
    scenario.uavs = {relay, client};
    return scenario;
}

void testRelayAssignmentEnergy() {
    const Scenario scenario = relayEnergyScenario();
    int returnRequests = 0;
    SimulationEngine engine(scenario, [&](const WorldSnapshot& world, const UAVSnapshot& request) {
        if (request.id == 63 && request.flightMode == FlightMode::ReturningHome) {
            ++returnRequests;
        }
        return directRoute(world, request);
    });
    const Vec2 relayPosition = scenario.uavs.front().position;
    const RelayAssignment assignment{63, 21, relayPosition};
    expectException<std::out_of_range>([&] {
        engine.applyRelayAssignments({assignment, {99, 21, relayPosition}});
    });
    engine.applyCommStatusUpdates({{63, CommStatus::Connected}});
    engine.start();
    engine.step(36.0);

    const UAVSnapshot idle = engine.getSnapshot().uavs.front();
    const double idleDebitPct = (36.0 * 150.0 / 3600.0) / 120.0 * 100.0;
    const double idleReturnWh = 22.0 * 150.0 / 3600.0;
    check(!idle.relayAssignedUavId && near(idle.batteryPct, 100.0 - idleDebitPct) &&
          idle.returnEnergy && near(idle.returnEnergy->requiredWh, idleReturnWh),
          "A connected Relay without an accepted assignment should use base power.");

    engine.applyCommStatusUpdates({{63, CommStatus::Disconnected}});
    engine.applyRelayAssignments({assignment});
    engine.step(36.0);
    const UAVSnapshot active = engine.getSnapshot().uavs.front();
    const double activeDebitPct = (36.0 * 200.0 / 3600.0) / 120.0 * 100.0;
    const double activeReturnWh = 22.0 * 200.0 / 3600.0;
    check(active.relayAssignedUavId == 21 && near(active.batteryPct, idle.batteryPct - activeDebitPct) &&
          active.returnEnergy && near(active.returnEnergy->requiredWh, activeReturnWh),
          "An active Relay assignment should increase battery use and the return estimate.");

    engine.applyRelayAssignments({{63, std::nullopt, std::nullopt}});
    check(!engine.getSnapshot().uavs.front().returnEnergy,
          "Cancelling an assignment should invalidate its higher-power estimate.");
    engine.step(36.0);
    const UAVSnapshot cancelled = engine.getSnapshot().uavs.front();
    check(!cancelled.relayAssignedUavId && near(cancelled.batteryPct, active.batteryPct - idleDebitPct) &&
          cancelled.returnEnergy && near(cancelled.returnEnergy->requiredWh, idleReturnWh) &&
          returnRequests == 1,
          "Cancellation should restore base power while keeping the reusable return route.");

    engine.applyRelayAssignments({assignment});
    engine.setTarget(63, relayPosition);
    engine.step(36.0);
    check(near(engine.getSnapshot().uavs.front().batteryPct, cancelled.batteryPct - idleDebitPct),
          "A manual target should end the assignment's power draw.");

    engine.applyRelayAssignments({assignment});
    engine.reset();
    engine.start();
    engine.step(36.0);
    check(near(engine.getSnapshot().uavs.front().batteryPct, 100.0 - idleDebitPct),
          "Reset should restore base power.");
}

void testRelayAssignmentAffectsReturnDecision() {
    Scenario scenario = relayEnergyScenario();
    scenario.uavs.front().batteryPct = 20.9;
    SimulationEngine idleEngine(scenario, directRoute);
    SimulationEngine activeEngine(scenario, directRoute);
    activeEngine.applyRelayAssignments({{63, 21, scenario.uavs.front().position}});

    idleEngine.start();
    activeEngine.start();
    idleEngine.step(0.05);
    activeEngine.step(0.05);
    const UAVSnapshot idle = idleEngine.getSnapshot().uavs.front();
    const UAVSnapshot returning = activeEngine.getSnapshot().uavs.front();
    const double returnWh = 22.0 * 150.0 / 3600.0;
    check(idle.flightMode == FlightMode::Completed && returning.flightMode == FlightMode::ReturningHome &&
          !returning.relayAssignedUavId && returning.returnEnergy &&
          near(returning.returnEnergy->requiredWh, returnWh),
          "Active service should trigger return sooner, then budget the route at base power.");

    activeEngine.step(22.0);
    const UAVSnapshot landed = activeEngine.getSnapshot().uavs.front();
    check(landed.flightMode == FlightMode::Completed &&
          landed.position.distanceTo(scenario.base.position) == 0.0 &&
          near(landed.batteryPct, 20.9 - returnWh / 120.0 * 100.0),
          "The ordered return should consume the base-power estimate after releasing the assignment.");
}

void testExactObstacleJoin() {
    const Vec2 center{70, 45};
    constexpr double radius = 12.0;
    const double edge = center.x + radius;
    const double outside = std::nextafter(edge, std::numeric_limits<double>::infinity());
    for (bool restricted : {false, true}) {
        Scenario tangent;
        auto flyer = drone(42, UAVType::Cargo, {edge, 15});
        flyer.target = {edge, 90};
        tangent.uavs.push_back(flyer);
        SimulationEngine checkTangent(tangent);
        const ZoneSpec contact{"contact", ZoneShape::Circle, center, 0, 0, radius};
        if (restricted) checkTangent.addNoFlyZone(contact);
        else checkTangent.addObstacle(contact);
        const auto start = checkTangent.getSnapshot().uavs.front();
        check(checkTangent.applyPathResult(1, start, {true, {flyer.position, {120, 15}, {120, 90}, flyer.target}, {}}),
              "A clear route around a circle must install.");
        check(!checkTangent.applyPathResult(1, start, {true, {flyer.position, flyer.target}, {}}),
              "An exactly tangent replacement must be rejected even with both endpoints outside.");
        for (const auto x : {std::nextafter(edge, center.x), edge, outside}) {
            Scenario scene;
            const ZoneSpec zone{"edge", ZoneShape::Circle, center, 0, 0, radius};
            (restricted ? scene.noFlyZones : scene.obstacles).push_back(zone);
            auto cargo = drone(42, UAVType::Cargo, {x, center.y});
            cargo.target = cargo.position;
            cargo.payloadWeightKg = 3.0;
            scene.uavs.push_back(cargo);
            bool detour = true;
            SimulationEngine engine(scene, [&](const WorldSnapshot& world, const UAVSnapshot& request) {
                if (detour && request.target.x == 160.0) {
                    return PathResult{true, {request.position, {100, 45}, {45, 45}, request.target}, {}};
                }
                return directRoute(world, request);
            });
            engine.start();
            engine.step(0.05);
            const auto original = engine.getSnapshot().uavs.front();
            engine.setTarget(42, {160, 45});
            const auto rejected = engine.getSnapshot().uavs.front();
            check(rejected.routeIssue && rejected.target.distanceTo(original.target) == 0 &&
                  rejected.speed == original.speed && rejected.cargo->delivered == original.cargo->delivered,
                  "A blocked later segment must not replace a stationary mission.");
            detour = false;
            engine.setTarget(42, {160, 45});
            const auto staged = engine.getSnapshot().uavs.front();
            check(staged.position.distanceTo(cargo.position) == 0 && staged.plannedPath.empty(),
                  "The replacement must start at the real position, with no snap to a grid center.");
            engine.step(0.05);
            const auto current = engine.getSnapshot().uavs.front();
            if (x > edge) {
                check(!current.routeIssue && current.position.x > outside && current.target.x == 160,
                      "A point just outside the boundary may move outwards.");
                check(!engine.applyPathResult(0, staged, {true, {staged.position, staged.target}, {}}),
                      "The result for an older position must be ignored.");
                check(!engine.applyPathResult(0, current, {true, {current.position, center, current.target}, {}}),
                      "An external replacement cannot cut through a zone.");
                check(!engine.getSnapshot().uavs.front().plannedPath.empty(), "Keep the clear route.");
            } else {
                check(current.routeIssue && current.position.x == x && current.target.x == x,
                      "A segment starting inside or on a closed boundary must be rejected.");
            }
        }
    }
}

void testLiveEditsAndRetryLimit() {
    Scenario scene;
    auto spec = drone(42, UAVType::Cargo, {30, 50});
    spec.target = {200, 50};
    spec.payloadWeightKg = 3;
    scene.uavs.push_back(spec);
    int requests = 0;
    SimulationEngine engine(scene, [&](const WorldSnapshot& world, const UAVSnapshot& request) {
        if (request.flightMode != FlightMode::ReturningHome) ++requests;
        return directRoute(world, request);
    });
    engine.start();
    engine.step(1);
    const auto moving = engine.getSnapshot().uavs.front();
    const ZoneSpec box{"wall", ZoneShape::Rectangle, {110, 45}, 10, 10, 0};
    check(!engine.zoneEditIssue(box), "A distant obstacle should be allowed.");
    engine.addObstacle(box);
    check(engine.getSnapshot().mapRevision == 1 && engine.zoneEditIssue(box),
          "Preflight checks must not revise the map.");
    expectException<std::invalid_argument>([&] { engine.addThreat({"wall", {30, 45}, 3, 5}); });
    expectException<std::invalid_argument>([&] {
        engine.addNoFlyZone({"bad", ZoneShape::Circle, {10, 5}, 0, 0, 0});
    });
    expectException<std::invalid_argument>([&] {
        engine.addObstacle({"bad", ZoneShape::Rectangle, {40, 20}, -1, 10, 0});
    });
    check(engine.getSnapshot().mapRevision == 1 && !engine.applyPathResult(0, moving, {}),
          "Invalid edits leave the revision unchanged. Stale plans must be ignored.");
    for (int tick = 0; tick < 400; ++tick) engine.step(0.05);
    const int settled = requests;
    for (int tick = 0; tick < 400; ++tick) engine.step(0.05);
    const auto blocked = engine.getSnapshot().uavs.front();
    check(requests == settled && requests >= 3 && blocked.routeIssue && blocked.position.x < 110 &&
          blocked.speed == 0 && blocked.cargo->payloadWeightKg == 3 && !blocked.cargo->delivered,
          "An unchanged blocked route cannot trigger an endless sequence of planner calls.");
    engine.setTarget(42, {85, 130});
    check(!engine.getSnapshot().uavs.front().routeIssue, "A clear new mission resets the rejection.");
    engine.addThreat({"cost", {60, 60}, 8, 0.5});
    engine.addNoFlyZone({"clear", ZoneShape::Circle, {300, 200}, 0, 0, 12});
    engine.step(0.05);
    const auto replanned = engine.getSnapshot();
    check(replanned.mapRevision == 3 && requests == settled + 2 && !replanned.uavs.front().plannedPath.empty() &&
          replanned.uavs.front().plannedPath.back().distanceTo({85, 130}) == 0,
          "Edits must invalidate the staged route and trigger one new plan for the same goal.");
    engine.reset();
    check(!engine.getSnapshot().uavs.front().routeIssue && !engine.getSnapshot().mapRevision,
          "Reset must discard the retry state.");
}

void testReturnCostForEachRole() {
    for (auto type : {UAVType::Recon, UAVType::Cargo, UAVType::Relay}) {
        Scenario scene;
        scene.base.position = {120, 125};
        auto spec = drone(1, type, {25, 35});
        spec.batteryPct = 19;
        if (type == UAVType::Recon) spec.sensorDuty = 0.75;
        if (type == UAVType::Cargo) spec.payloadWeightKg = 4;
        scene.uavs.push_back(spec);
        SimulationEngine engine(scene, [](const WorldSnapshot&, const UAVSnapshot& u) {
            return PathResult{true, {u.position, {120, 35}, u.target}, {}};
        });
        engine.start();
        engine.step(0.05);
        auto u = engine.getSnapshot().uavs.front();
        const auto estimate = u.returnEnergy;
        check(estimate && u.flightMode == FlightMode::ReturningHome && !u.landedAtBase,
              "Each type must budget the route before landing.");
        for (int tick = 0; tick < 500 && !u.landedAtBase; ++tick) {
            engine.step(0.05);
            u = engine.getSnapshot().uavs.front();
        }
        const double capacity = type == UAVType::Recon ? 100.0 : type == UAVType::Cargo ? 160.0 : 120.0;
        // Match the absolute Wh tolerance of testReturnCornerMatchesEnergyEstimate.
        const double flownWh = (spec.batteryPct - u.batteryPct) * capacity / 100.0;
        check(u.landedAtBase && u.position.distanceTo(scene.base.position) == 0 &&
              near(estimate->reserveWh, capacity * 0.2) &&
              std::abs(estimate->requiredWh - flownWh) < 1e-8,
              "The estimated Wh must match actual consumption on the curved return.");
        if (type == UAVType::Cargo) {
            check(!u.cargo->delivered && u.cargo->payloadWeightKg == 4, "RTL preserves undelivered cargo.");
        }
        engine.step(1);
        check(engine.getSnapshot().uavs.front().batteryPct == u.batteryPct, "A landed UAV draws no power.");
    }
}

} // namespace

int main() {
    testExactObstacleJoin();
    testLiveEditsAndRetryLimit();
    testReturnCostForEachRole();
    testRunLoop();
    testCommandsAndReset();
    testInvalidInputs();
    testWaypointFollowing();
    testRouteInvalidation();
    testInsufficientReturnEnergy();
    testEmergencyRemainsStopped();
    testLowBatteryReturnDuringMission();
    testReturnBudgetUsesRoute();
    testReturnCornerMatchesEnergyEstimate();
    testReturnThresholdCrossedDuringStep();
    testReturnArrivesOnLastEnergy();
    testReturnWithoutPlanner();
    testReturnReplanFailure();
    testAutomaticPathRequests();
    testInvalidPlannerBatch();
    testCommunicationUpdates();
    testRelayAssignments();
    testRelayReorientsBeforeTakingReplacementRoute();
    testMovingRetargetAndLanding();
    testBlockedRelayRejoin();
    testShortRelayApproach();
    testRejectedRelayProjection();
    testBrakingAfterRouteLoss();
    testMapChangeInvalidatesStagedRelayPath();
    testUnreachableRelayAssignmentKeepsMission();
    testInvalidRelayAssignments();
    testLowBatteryCancelsRelayAssignment();
    testSteeringCommands();
    testIdleAndCompletedFlightModes();
    testMovementConstraints();
    testTurnAwayFromBoundary();
    testBrakingBeforeObstacle();
    testRouteBrakingAfterDeviation();
    testRepeatedBlockReportsAndReplans();
    testSteeringValidationAndReturnPriority();
    testCargoDeliveryAndUnloadedReturnEstimate();
    testCargoPayloadAffectsReturnDecision();
    testReconPatrolSequence();
    testReconSensorDutyAffectsReturn();
    testRelayAssignmentEnergy();
    testRelayAssignmentAffectsReturnDecision();
}
