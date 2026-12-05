
#include "core/SimulationEngine.h"
#include "navigation/NavigationService.h"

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

CommStatus statusOf(const std::vector<CommStatusUpdate>& updates, int id) {
    for (const auto& update : updates) {
        if (update.uavId == id) {
            return update.status;
        }
    }

    throw std::runtime_error("Communication status not found");
}

void testRouteAndReplanning() {
    Scenario scenario;
    scenario.map = {300.0, 200.0, 10.0};
    scenario.base.position = {10.0, 10.0};
    scenario.uavs.push_back(makeUav(1, UAVType::Recon, {20.0, 40.0}, {160.0, 40.0}));

    NavigationService navigation;
    navigation.configureFromScenario(scenario);

    int knownRevision = 0;
    int missionPlanningCalls = 0;
    int returnPlanningCalls = 0;

    SimulationEngine engine(scenario, [&](const WorldSnapshot& world, const UAVSnapshot& uav) {
        if (world.mapRevision > knownRevision) {
            navigation.onMapChanged({
                world.mapRevision,
                world.threats,
                world.obstacles,
                world.noFlyZones
            });
            knownRevision = world.mapRevision;
        }

        if (uav.flightMode == FlightMode::ReturningHome) {
            ++returnPlanningCalls;
        } else {
            ++missionPlanningCalls;
        }
        return navigation.planPath(uav.position, uav.target);
    });

    engine.start();
    engine.step(0.05);

    const auto first = engine.getSnapshot();

    check(missionPlanningCalls == 1 && returnPlanningCalls == 1,
          "Core requests the initial A* mission route and return assessment");
    check(!first.uavs[0].plannedPath.empty(), "Core stores remaining waypoints");
    check(first.uavs[0].returnEnergy.has_value(), "Core estimates energy from the A* return route");

    const Vec2 initialPosition = scenario.uavs[0].position;
    Vec2 currentPosition = first.uavs[0].position;
    for (int tick = 0; tick < 20 && currentPosition.distanceTo(initialPosition) == 0.0; ++tick) {
        engine.step(0.05);
        currentPosition = engine.getSnapshot().uavs[0].position;
    }
    check(currentPosition.distanceTo(initialPosition) > 0.0, "UAV moves after turning toward the route");
    check(missionPlanningCalls == 1 && returnPlanningCalls == 1,
          "Core reuses the mission route and nearby return assessment");

    ZoneSpec zone;
    zone.id = "new-no-fly";
    zone.shape = ZoneShape::Rectangle;
    zone.position = {70.0, 30.0};
    zone.width = 20.0;
    zone.height = 30.0;

    engine.addNoFlyZone(zone);
    engine.step(0.05);

    const auto updated = engine.getSnapshot();

    check(updated.mapRevision == 1, "Core increments map revision");
    check(knownRevision == 1, "Navigation receives new map");
    check(missionPlanningCalls == 2 && returnPlanningCalls == 2,
          "Core requests a replacement mission route and return assessment");
    check(!updated.uavs[0].plannedPath.empty(), "Replacement route is installed");
    check(navigation.planPath(updated.uavs[0].position, updated.uavs[0].target).success,
          "Updated map remains routable");
}

void testRelayIntegration() {
    Scenario scenario;
    scenario.map = {300.0, 150.0, 10.0};
    scenario.base.position = {10.0, 60.0};
    scenario.base.commRange = 75.0;

    scenario.uavs = {
        makeUav(1, UAVType::Relay, {50.0, 60.0}, {50.0, 60.0}, 85.0),
        makeUav(2, UAVType::Recon, {150.0, 60.0}, {150.0, 60.0}, 85.0),
        makeUav(3, UAVType::Cargo, {25.0, 60.0}, {25.0, 60.0}, 40.0)
    };

    NavigationService navigation;
    navigation.configureFromScenario(scenario);

    SimulationEngine engine(scenario, [&](const WorldSnapshot&, const UAVSnapshot& uav) {
        return navigation.planPath(uav.position, uav.target);
    });

    auto connections = navigation.analyzeConnections(engine.getSnapshot());

    check(statusOf(connections, 2) == CommStatus::Disconnected, "Target initially disconnected");

    engine.applyCommStatusUpdates(connections);

    check(engine.getSnapshot().uavs[1].commStatus == CommStatus::Disconnected,
          "Core applies communication status");

    const auto assignments = navigation.assignRelayTargets(engine.getSnapshot());

    check(assignments.size() == 1, "Navigation creates relay assignment");
    check(assignments[0].relayUavId == 1, "Correct relay selected");
    check(assignments[0].assignedUavId == 2, "Correct target selected");

    engine.applyRelayAssignments(assignments);

    const auto assigned = engine.getSnapshot();

    check(assigned.uavs[0].relayAssignedUavId == 2, "Core stores relay assignment");
    check(assigned.uavs[0].target.distanceTo(*assignments[0].target) < 1e-8,
          "Core updates relay destination");

    engine.start();

    bool restored = false;

    for (int tick = 0; tick < 400; ++tick) {
        engine.step(0.05);

        connections = navigation.analyzeConnections(engine.getSnapshot());
        engine.applyCommStatusUpdates(connections);

        if (statusOf(connections, 2) != CommStatus::Disconnected) {
            restored = true;
            break;
        }
    }

    check(restored, "Moving relay restores connection");
    check(engine.getSnapshot().uavs[1].commStatus == CommStatus::Relayed,
          "Core publishes relayed status");
}

void testSteeringIntegration() {
    Scenario scenario;
    scenario.map = {300.0, 200.0, 10.0};
    scenario.base.position = {10.0, 10.0};

    scenario.uavs = {
        makeUav(1, UAVType::Recon, {20.0, 60.0}, {170.0, 60.0}),
        makeUav(2, UAVType::Cargo, {35.0, 60.0}, {35.0, 60.0})
    };

    NavigationService navigation;
    navigation.configureFromScenario(scenario);

    SimulationEngine engine(scenario, [&](const WorldSnapshot&, const UAVSnapshot& uav) {
        return navigation.planPath(uav.position, uav.target);
    });

    engine.start();
    engine.step(0.05);

    const auto before = engine.getSnapshot();
    const auto commands = navigation.computeSteering(before);

    bool found = false;

    for (const auto& command : commands) {
        if (command.uavId == 1 && command.avoidanceActive) {
            found = true;
        }
    }

    check(found, "Navigation detects collision risk");

    engine.step(0.05, commands);

    const auto after = engine.getSnapshot();

    check(after.uavs[0].flightMode == FlightMode::Evading,
          "Core applies collision avoidance steering");
    check(after.simTimeSec > before.simTimeSec, "Simulation advances");
}

int main() {
    try {
        testRouteAndReplanning();
        testRelayIntegration();
        testSteeringIntegration();

        std::cout << "Navigation-Core integration tests passed\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Navigation-Core integration test failed: " << ex.what() << '\n';
        return 1;
    }
}
