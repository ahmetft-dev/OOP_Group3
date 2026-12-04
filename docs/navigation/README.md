
# AeroGrid Navigation Module

## Ownership

Member 2 - Navigation and Swarm Algorithms

Language: C++17
Dependencies: Core shared types and SimulationEngine
GUI dependency: None

## Implemented Components

- GridMap: Grid representation and blocked cells
- AStarSolver: A* route planning
- DynamicReplanner: Route planning with map revisions
- BoidsCalculator: Swarm steering adjustments
- CollisionAvoidance: Nearby UAV collision avoidance
- FormationController: V and Circle formations
- CommNetworkGraph: UAV connectivity analysis
- RelayCoordinator: Communication relay assignment
- NavigationService: Navigation algorithm facade
- NavigationRuntime: Core and Navigation coordination

## Public Integration API

Include:

    #include "navigation/NavigationRuntime.h"

Construct NavigationRuntime using a validated Scenario.

Main operations:

    NavigationRuntime runtime(scenario);

    runtime.start();
    runtime.step(0.05);

    WorldSnapshot snapshot = runtime.getSnapshot();

    runtime.pause();
    runtime.reset();

    runtime.setTarget(uavId, target);
    runtime.addThreat(threat);
    runtime.addNoFlyZone(zone);
    runtime.changeFormation(formation);

## Integration Rules

NavigationRuntime owns the SimulationEngine instance.

Do not create another SimulationEngine for the same live simulation.

Do not call SimulationEngine::step separately when using NavigationRuntime.

Only NavigationRuntime::step should advance the live simulation.

Recommended simulation step: 0.05 seconds (20 Hz).

GUI rendering may run independently of simulation timing.

GUI and Telemetry must read WorldSnapshot rather than modify UAV objects.

The validated Scenario is provided by the Scenario IO module.

NavigationRuntime handles map updates, path planning, steering,
communication updates and relay assignments.

GUI must handle exceptions from invalid commands or runtime failures.

## CMake

Enable the Navigation module:

    -DAEROGRID_BUILD_NAVIGATION=ON

Library targets:

    aerogrid_navigation
    aerogrid_navigation_runtime

Consumers requiring the full simulation should link:

    aerogrid_navigation_runtime

Do not link only aerogrid_navigation when using NavigationRuntime.

## Build and Tests

Configure:

    cmake -S . -B build/navigation -DAEROGRID_BUILD_NAVIGATION=ON -DBUILD_TESTING=ON

Build:

    cmake --build build/navigation --parallel

Test:

    ctest --test-dir build/navigation --output-on-failure

Current local verification: 18/18 CTest tests passed.

## Responsibilities of Other Modules

Core:
- Owns UAV state and enforces movement constraints.

GUI:
- Calls NavigationRuntime public methods.
- Displays WorldSnapshot data.
- Provides map interaction and simulation controls.

Scenario IO:
- Loads and validates Scenario input.

Telemetry:
- Records WorldSnapshot data.
- Handles logging and replay independently.

## Current Limitations

- Formation steering uses a basic leader-following approach.
- Obstacle-blocked formation movement falls back to route following.
- Relay coordination may create one new assignment per step.
- Automatic release of completed relay assignments is not implemented.
- Advanced multi-relay optimization is not implemented.

These limitations are outside the current minimum integration scope.

## Integration Status

Navigation algorithms: Implemented
NavigationService: Implemented
NavigationRuntime: Implemented
Core integration tests: Implemented
Qt GUI integration: Owned by GUI member
Scenario IO integration: Owned by Data member
Telemetry integration: Owned by Data member
