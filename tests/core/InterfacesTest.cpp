#include <iostream>
#include "CoreCheck.h"

#include "core/Types.h"
#include "io/Scenario.h"
#include "navigation/NavigationTypes.h"

using namespace std;

int main() {

    // Test 1: UAVSnapshot
    UAVSnapshot uav;

    uav.id = 1;
    uav.type = UAVType::Recon;
    uav.position = {100.0, 200.0};
    uav.batteryPct = 85.0;

    CORE_CHECK(uav.id == 1);
    CORE_CHECK(uav.type == UAVType::Recon);
    CORE_CHECK(uav.position.x == 100.0);
    CORE_CHECK(uav.batteryPct == 85.0);

    cout << "Test 1 passed: UAVSnapshot" << endl;

    // Test 2: WorldSnapshot
    WorldSnapshot world;

    world.simTimeSec = 12.0;
    world.uavs.push_back(uav);

    CORE_CHECK(world.uavs.size() == 1);
    CORE_CHECK(world.simTimeSec == 12.0);

    cout << "Test 2 passed: WorldSnapshot" << endl;

    // Test 3: Snapshot copy independence
    WorldSnapshot copiedWorld = world;

    copiedWorld.uavs[0].batteryPct = 10.0;
    copiedWorld.uavs[0].position.x = 999.0;

    CORE_CHECK(world.uavs[0].batteryPct == 85.0);
    CORE_CHECK(world.uavs[0].position.x == 100.0);

    cout << "Test 3 passed: Snapshot independence" << endl;

    // Test 4: Scenario
    Scenario scenario;

    UAVSpec spec;

    spec.id = 1;
    spec.type = UAVType::Cargo;
    spec.position = {50.0, 50.0};
    spec.target = {700.0, 300.0};
    spec.maxSpeed = 25.0;
    spec.commRange = 200.0;

    scenario.uavs.push_back(spec);

    CORE_CHECK(scenario.uavs.size() == 1);
    CORE_CHECK(scenario.uavs[0].maxSpeed == 25.0);
    CORE_CHECK(!scenario.seed.has_value());

    cout << "Test 4 passed: Scenario" << endl;

    // Test 5: PathResult
    PathResult path;

    path.success = true;

    path.waypoints = {
        {0.0, 0.0},
        {100.0, 0.0},
        {100.0, 100.0}
    };

    CORE_CHECK(path.success);
    CORE_CHECK(path.waypoints.size() == 3);

    cout << "Test 5 passed: PathResult" << endl;

    // Test 6: SteeringCommand
    SteeringCommand command;

    command.uavId = 1;
    command.desiredVelocity = {3.0, 4.0};

    CORE_CHECK(command.uavId == 1);
    CORE_CHECK(command.desiredVelocity.length() == 5.0);

    cout << "Test 6 passed: SteeringCommand" << endl;

    // Test 7: Communication update
    CommStatusUpdate comm;

    comm.uavId = 1;
    comm.status = CommStatus::Relayed;

    CORE_CHECK(comm.status == CommStatus::Relayed);

    cout << "Test 7 passed: Communication update" << endl;

    // Test 8: RelayAssignment
    RelayAssignment assignment;

    assignment.relayUavId = 3;
    assignment.assignedUavId = 1;
    assignment.target = Vec2{200.0, 300.0};

    CORE_CHECK(assignment.target.has_value());
    CORE_CHECK(assignment.assignedUavId.value() == 1);

    cout << "Test 8 passed: RelayAssignment" << endl;

    cout << "\nAll Interface tests passed!" << endl;

    return 0;
}