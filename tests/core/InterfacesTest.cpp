#include <iostream>
#include <cassert>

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

    assert(uav.id == 1);
    assert(uav.type == UAVType::Recon);
    assert(uav.position.x == 100.0);
    assert(uav.batteryPct == 85.0);

    cout << "Test 1 passed: UAVSnapshot" << endl;

    // Test 2: WorldSnapshot
    WorldSnapshot world;

    world.simTimeSec = 12.0;
    world.uavs.push_back(uav);

    assert(world.uavs.size() == 1);
    assert(world.simTimeSec == 12.0);

    cout << "Test 2 passed: WorldSnapshot" << endl;

    // Test 3: Snapshot copy independence
    WorldSnapshot copiedWorld = world;

    copiedWorld.uavs[0].batteryPct = 10.0;
    copiedWorld.uavs[0].position.x = 999.0;

    assert(world.uavs[0].batteryPct == 85.0);
    assert(world.uavs[0].position.x == 100.0);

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

    assert(scenario.uavs.size() == 1);
    assert(scenario.uavs[0].maxSpeed == 25.0);
    assert(!scenario.seed.has_value());

    cout << "Test 4 passed: Scenario" << endl;

    // Test 5: PathResult
    PathResult path;

    path.success = true;

    path.waypoints = {
        {0.0, 0.0},
        {100.0, 0.0},
        {100.0, 100.0}
    };

    assert(path.success);
    assert(path.waypoints.size() == 3);

    cout << "Test 5 passed: PathResult" << endl;

    // Test 6: SteeringCommand
    SteeringCommand command;

    command.uavId = 1;
    command.desiredVelocity = {3.0, 4.0};

    assert(command.uavId == 1);
    assert(command.desiredVelocity.length() == 5.0);

    cout << "Test 6 passed: SteeringCommand" << endl;

    // Test 7: Communication update
    CommStatusUpdate comm;

    comm.uavId = 1;
    comm.status = CommStatus::Relayed;

    assert(comm.status == CommStatus::Relayed);

    cout << "Test 7 passed: Communication update" << endl;

    // Test 8: RelayAssignment
    RelayAssignment assignment;

    assignment.relayUavId = 3;
    assignment.assignedUavId = 1;
    assignment.target = Vec2{200.0, 300.0};

    assert(assignment.target.has_value());
    assert(assignment.assignedUavId.value() == 1);

    cout << "Test 8 passed: RelayAssignment" << endl;

    cout << "\nAll Interface tests passed!" << endl;

    return 0;
}