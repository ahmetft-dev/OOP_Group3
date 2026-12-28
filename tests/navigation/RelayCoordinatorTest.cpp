#include "navigation/RelayCoordinator.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

UAVSnapshot makeUav(int id, UAVType type, Vec2 position, double range) {
    UAVSnapshot uav;
    uav.id = id;
    uav.type = type;
    uav.position = position;
    uav.commRange = range;
    uav.maxSpeed = 20.0;
    uav.batteryPct = 90.0;
    return uav;
}

int main() {
    try {
        WorldSnapshot world;
        world.map = {300.0, 150.0, 10.0};
        world.base.position = {10.0, 60.0};
        world.base.commRange = 75.0;

        world.uavs = {
            makeUav(1, UAVType::Relay, {50.0, 60.0}, 85.0),
            makeUav(2, UAVType::Recon, {150.0, 60.0}, 85.0),
            makeUav(3, UAVType::Cargo, {25.0, 60.0}, 40.0)
        };

        CommNetworkGraph network;
        RelayCoordinator coordinator;

        const auto before = network.analyzeConnections(world);

        check(before[0].status == CommStatus::Connected, "Relay connected to base");
        check(before[1].status == CommStatus::Disconnected, "Target initially disconnected");
        check(before[2].status == CommStatus::Connected, "Existing UAV connected");

        const auto assignments = coordinator.assignTargets(world);

        check(assignments.size() == 1, "One relay assignment created");
        check(assignments[0].relayUavId == 1, "Correct relay selected");
        check(assignments[0].assignedUavId.has_value(), "Assigned UAV exists");
        check(*assignments[0].assignedUavId == 2, "Correct target selected");
        check(assignments[0].target.has_value(), "Relay target exists");

        WorldSnapshot predicted = world;
        predicted.uavs[0].position = *assignments[0].target;

        const auto after = network.analyzeConnections(predicted);

        check(after[0].status == CommStatus::Connected, "Relay remains connected");
        check(after[1].status == CommStatus::Relayed, "Disconnected UAV restored");
        check(after[2].status == CommStatus::Connected, "Existing connection preserved");

        check(world.uavs[0].position.x == 50.0, "Original world unchanged");

        world.uavs[0].batteryPct = 20.0;
        check(coordinator.assignTargets(world).empty(), "Low battery relay rejected");

        world.uavs[0].batteryPct = 90.0;
        world.uavs[0].flightMode = FlightMode::ReturningHome;
        check(coordinator.assignTargets(world).empty(), "Returning relay rejected");

        world.uavs[0].flightMode = FlightMode::Idle;
        world.uavs[0].relayAssignedUavId = 2;
        // Core stores the ordered hover point as the relay's current target.
        world.uavs[0].target = *assignments[0].target;
        check(coordinator.assignTargets(world).empty(), "Working assignment gets no new order");

        const auto isCancel = [](const std::vector<RelayAssignment>& orders) {
            return orders.size() == 1 && orders[0].relayUavId == 1 &&
                   !orders[0].assignedUavId && !orders[0].target;
        };
        world.uavs[1].position = {90.0, 60.0};
        world.base.commRange = 120.0;
        world.uavs[1].commRange = 120.0;
        check(isCancel(coordinator.assignTargets(world)), "Released once the direct link works");
        world.uavs[1].position = {129.0, 60.0};
        check(coordinator.assignTargets(world).empty(), "No release at the very edge of range");
        world.uavs[1].flightMode = FlightMode::Completed;
        check(isCancel(coordinator.assignTargets(world)),
              "A target that stays put needs no range margin");
        world.uavs[1].flightMode = FlightMode::Idle;
        world.base.commRange = 75.0;
        world.uavs[1].commRange = 85.0;

        world.uavs[1].position = {140.0, 110.0};
        const auto moved = coordinator.assignTargets(world);
        check(moved.size() == 1 && moved[0].assignedUavId == 2 && moved[0].target &&
              moved[0].target->distanceTo(*assignments[0].target) > 1.0,
              "Relay follows a target that left the planned chain");

        world.uavs[1].position = {290.0, 60.0};
        check(isCancel(coordinator.assignTargets(world)), "Unreachable target releases the relay");
        world.uavs[1].position = {150.0, 60.0};

        world.uavs[0].relayAssignedUavId.reset();
        world.uavs[1].position = {290.0, 60.0};
        check(coordinator.assignTargets(world).empty(), "Unreachable target rejected");

        world.uavs[1].position = {150.0, 60.0};

        ZoneSpec obstacle;
        obstacle.id = "blocked-bridge";
        obstacle.shape = ZoneShape::Rectangle;
        obstacle.position = {60.0, 0.0};
        obstacle.width = 30.0;
        obstacle.height = 150.0;

        world.noFlyZones.push_back(obstacle);

        check(coordinator.assignTargets(world).empty(), "Blocked relay positions rejected");

        world.noFlyZones.clear();

        bool rejected = false;

        try {
            RelayCoordinator invalid(10.0);
            (void)invalid;
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Invalid battery threshold rejected");

        world.uavs[0].flightMode = FlightMode::Completed;
        check(coordinator.assignTargets(world).size() == 1, "Completed relay can receive new assignment");

        std::cout << "RelayCoordinator tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr << "RelayCoordinator test failed: " << ex.what() << '\n';
        return 1;
    }
}
