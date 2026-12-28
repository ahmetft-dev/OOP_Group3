# AeroGrid - Interface Contract

Version: 1.1
Language: C++17
Architecture: Modular C++ / Qt / Python JSON

## 1. Module Ownership

Member 1: Core and SimulationEngine
Member 2: Navigation and Swarm Algorithms
Member 3: Qt GUI and Tactical Map
Member 4: Scenario, Telemetry and Replay

## 2. Shared Headers

- include/core/Types.h
- include/io/Scenario.h
- include/navigation/NavigationTypes.h

Shared types must not be duplicated in other modules.

Changes to shared interfaces must be documented and
approved by the project lead.

## 3. Coordinate System and Units

- Simulation is two-dimensional.
- Origin is the top-left corner of the map.
- Positive X points right.
- Positive Y points down.
- Coordinates use simulation units.
- Velocity uses simulation units per second.
- Heading uses radians.
- Heading zero points along positive X.
- Positive heading rotates clockwise on the map.
- Time is measured in seconds.
- Battery percentage is between 0 and 100.
- Battery energy is measured in Wh.
- Communication range uses simulation units.
- Altitude is simulated telemetry, not 3D physics.

## 4. Simulation Timing

The recommended fixed simulation step is 0.05 seconds.

Simulation frequency: 20 Hz.

GUI rendering frequency is independent of simulation
frequency.

The GUI simulation timer advances the live simulation with one
`NavigationRuntime::step(dt)` call per tick.

A valid step while paused leaves simulation time unchanged.
Non-positive or non-finite time steps throw `std::invalid_argument`.

## 5. Runtime Ownership

`NavigationRuntime` owns one `SimulationEngine` and one `NavigationService`
for the live simulation. The engine owns the live simulation state.

Only the Core module may modify real UAV objects.

Navigation produces calculated results and commands.

Telemetry and Replay must not modify live UAV objects.

## 6. Scenario Contract

Scenario describes the initial simulation state.

ScenarioLoader reads and validates JSON files.

The application constructs `NavigationRuntime` with the validated `Scenario`.
The runtime initializes Core and Navigation from that scenario.

UAVSpec contains initial UAV parameters.

Create a new world from a validated scenario before starting a flight.
Use unique positive UAV IDs and one of Recon, Cargo or Relay. Scenario
files require positive finite speed and communication ranges. The engine
also supports stationary and zero-range test fixtures and a blocked base
for return-failure tests. Battery percentage must be finite and in [0,100].
Use the role-specific fields below only for the corresponding aircraft.
Editing a preflight roster requires building a new scenario. There is no
in-flight insertion API that preserves live time and replay history.

`UAVSpec::maxTurnRateRadPerSec` and `UAVSpec::maxAcceleration` must be finite
and positive. Their defaults are π radians per second and 60 simulation
units per second squared.

UAVSnapshot contains current UAV data.

JSON is not used as a live runtime database.

MapSpec defaults are example configuration values,
not replacements for missing required JSON fields.

Base communication range defaults to 250 units.
An optional JSON base.comm_range can override it.

### Cargo delivery

Cargo scenarios can set `UAVSpec.payloadWeightKg` to a finite, non-negative
weight in kilograms. The default is zero. The mission target is the delivery
point. A new mission target updates the point while delivery is pending.

A Cargo snapshot includes `cargo.payloadWeightKg`, `cargo.deliveryPoint`
and `cargo.delivered`. Completing the mission at the delivery point releases
the payload once. A return to base carries any remaining payload. Reset
restores the scenario's package and delivery point.

Cargo uses a simulation power model of 240 W empty plus 20 W per carried
kilogram. Movement, battery consumption, and return energy estimates use
the same power draw. If delivery occurs during a step, the rest of that
step uses empty power.

### Recon patrol

Recon scenarios can provide ordered map points in `UAVSpec.patrolWaypoints`.
Core requests a route to the first point, advances on arrival, and cycles
back after the last point. Coincident points are skipped between legs. A
single-location patrol holds after arrival. A manual target replaces the
patrol, a return order takes priority, and reset restores the starting list.
With an empty list, Recon uses its ordinary scenario target.

`UAVSpec.sensorDuty` is a finite fraction from 0 to 1 and defaults to 0.
The simulation model uses 100 W plus `40 W * sensorDuty` while powered,
including on the return leg. Actual battery use and return estimates use
this power draw. The Recon snapshot exposes the configured duty and the
zero-based patrol target index while a patrol is active.

## 7. Geometry Contract

Positions, patrol points, targets, zone anchors and route waypoints use
half-open bounds `0 <= x < width` and `0 <= y < height`. Dimensions, cell
size and radii must be finite and positive. Radar costs must be finite.

ZoneSpec supports Rectangle and Circle.

For Rectangle:
- position is the top-left corner.
- width and height must be positive.
- radius is unused.

For Circle:
- position is the center.
- radius must be positive.
- width and height are unused.

ThreatZone uses a center, radius and cost.

Obstacle and no-fly zones are non-traversable.

Radar zones use a non-negative traversal cost.

Core accepts circular and rectangular physical obstacles and no-fly areas.
The boundary belongs to the blocked area, including tangent contact. A
partly occupied grid cell can contain a valid start. Navigation must plan
from the actual point and Core checks each connecting segment. Never move
the UAV to a cell center to make the request succeed.

Zone IDs must be nonempty and unique across all three zone lists.

## 8. Snapshot Contract

WorldSnapshot represents a complete observable
simulation state at simTimeSec.

`NavigationRuntime::getSnapshot()` returns a `WorldSnapshot` by value from
its engine.

Consumers must treat snapshots as read-only data.

Snapshots must not contain mutable pointers to
live UAV objects.

UAVSnapshot.speed is the magnitude of velocity.

UAVSnapshot.plannedPath contains remaining waypoints.

The GUI can draw a path from the current position
through the remaining waypoints.

UAVSnapshot.target represents the active or last
assigned target.

FlightMode and CommStatus are independent states.

## 9. SimulationEngine API

This is the Core API used by `NavigationRuntime` and Core tests. Application
code uses the runtime API described below for the live simulation.

```cpp
explicit SimulationEngine(const Scenario& scenario);

void start() noexcept;
void pause() noexcept;
void reset();

bool isRunning() const noexcept;

void step(double dt);

void setTarget(int uavId, Vec2 target);

void addThreat(const ThreatZone& threat);

void addObstacle(const ZoneSpec& obstacle);

void addNoFlyZone(const ZoneSpec& zone);

void changeFormation(FormationType formation);

WorldSnapshot getSnapshot() const;
```

reset() restores the initial Scenario and resets
simulation time and map revision.

For interactive placement, the engine exposes
`std::optional<std::string> SimulationEngine::zoneEditIssue(const ZoneSpec&) const`.
Call it immediately before adding a physical obstacle or no-fly area.
A reason means the editor should leave the world unchanged and display
the reason. It checks shape, ID, base, current positions and straight
braking paths. This Core preflight is separate from the runtime facade.
Authoritative scenario changes may force a closure. Each accepted edit
increments the revision once and invalidates staged paths and cached
turns. If a new hard zone covers an airborne mission's braking path,
the next step records a safety stop without advancing the position.
An available detour can start from rest on the following step. A failed
return to a closed base produces an Emergency with a reason.

## 10. Navigation APIs

### NavigationService API

```cpp
void configureFromScenario(const Scenario& scenario);

PathResult planPath(Vec2 start, Vec2 goal);

void onMapChanged(const MapChange& change);

std::vector<SteeringCommand> computeSteering(
    const WorldSnapshot& world,
    double dt = 0.05
);

std::vector<CommStatusUpdate> analyzeConnections(
    const WorldSnapshot& world
);

std::vector<RelayAssignment> assignRelayTargets(
    const WorldSnapshot& world
);
```

NavigationService must not modify UAV positions.

### NavigationRuntime API

Include `navigation/NavigationRuntime.h` to use the integrated simulation API.

```cpp
explicit NavigationRuntime(const Scenario& scenario);

void start() noexcept;
void pause() noexcept;
void reset();
void step(double dt);
bool isRunning() const noexcept;
WorldSnapshot getSnapshot() const;
const FormationStatus& formationStatus() const noexcept;

void setTarget(int uavId, Vec2 target);
void addThreat(const ThreatZone& threat);
void addObstacle(const ZoneSpec& obstacle);
void addNoFlyZone(const ZoneSpec& zone);
void changeFormation(FormationType formation);
```

A new runtime starts paused. `reset()` restores the initial scenario in both
Core and Navigation, resets simulation time and map revision to zero, and
pauses the simulation.

During a running step, the runtime synchronizes map changes with Navigation,
updates communication status, applies relay assignments, and computes
steering with the same `dt` as the engine. It then advances Core, which requests any pending routes through
the runtime's planner, and refreshes communication status for the resulting
state.

See the [Navigation module guide](navigation/README.md) for integration
examples.

## 11. PathResult Contract

For successful results:

- success is true.
- waypoints contains a valid path.
- Start and goal are included.
- reason is empty.

`NavigationService::planPath` removes intermediate points that continue in
the same direction along a straight segment. It keeps the exact start,
goal, and turns so the engine can follow the same route without braking at
every grid cell.

For unsuccessful results:

- success is false.
- waypoints is empty.
- reason contains an explanation.

If start equals goal, a one-point successful path
is valid.

The engine must not follow an invalidated old path.

```cpp
bool SimulationEngine::applyPathResult(
    int plannedMapRevision,
    const UAVSnapshot& plannedUav,
    const PathResult& result
);
```

Use the map revision and UAV snapshot taken when requesting the route.
The engine returns false if the revision, position, or target has changed,
or if the UAV is in Emergency or has completed its return home.
A current failed external result clears the active path. A successful
external replacement that crosses an obstacle or no-fly area is rejected
before altering the existing route. Changing the map clears all routes.

Core can receive a route provider through the optional
`SimulationEngine(const Scenario&, PathPlanner)` constructor. The provider
takes `const WorldSnapshot&` and `const UAVSnapshot&` and returns `PathResult`.
It only reads the supplied snapshots and does not call back into the engine.

The first running step requests the initial routes. A changed target requests
one route, a map revision requests all routes, and reset schedules the initial
routes again. Each batch uses the same world snapshot before movement.
For a return assessment, the separate UAV request uses the base as its
target and `ReturningHome` as its projected mode. Core validates the batch
before applying any route or return decision. The scenario-only constructor
accepts externally planned routes via `applyPathResult`.

### Low-battery return

Core estimates the time to fly the validated return route using the same
obstacle-checked turns, acceleration, and braking as route following. Required Wh is simulated power
in watts multiplied by route time in seconds and divided by 3600. The
reserve is 20 percent of battery capacity.

When remaining energy reaches required Wh plus reserve Wh, Core cancels
the mission route and requests a return. Without a usable estimate, the
reserve alone triggers the return. During a mission, Core reuses a nearby
return route while the UAV can safely join it and the map revision is
current. The returned estimate is recalculated from the current position
and heading while that route is reusable.

`UAVSnapshot.returnEnergy` contains the estimated `requiredWh` and
`reserveWh` when a route can be assessed. During a return it shows the
estimate from the latest accepted plan. The reserve sets the diversion
threshold. Available energy only needs to cover the route itself to fly
an ordered return.

A UAV awaiting an external result stays in `ReturningHome`. A confirmed
unavailable route or insufficient energy for an ordered return sets
`Emergency`, clears the route, and stops the UAV. The snapshot's
`emergencyReason` includes the planner's failure message when it supplies
one. Battery depletion before arrival also sets `Emergency`. Arrival at
base completes the return and ends power consumption. Reset restores the
scenario and clears the return order and diagnostic state.

`UAVSnapshot.landedAtBase` is true only after a completed return order.
A mission that ends at the base is still an ordinary mission. Keep landed
aircraft in the snapshot and in recordings. Exclude them from airborne
separation measurements and preserve the flag on replay. Reset clears it.

Core treats the base as a single landing point. Among ready returns the
nearest UAV gets clearance first (scenario order breaks ties). It keeps
clearance for the whole return. Other returning UAVs wait at their starting
positions, with `Waiting for landing clearance.` in `routeIssue`. They draw
power while waiting. If the remaining battery cannot cover the flight,
Core reports an Emergency. Map changes require fresh routes and energy
estimates. This queue only serializes returns. Navigation still needs to
keep airborne traffic clear of waiting aircraft and the active return path.

## 12. Steering Contract

SteeringCommand contains a UAV ID and desired velocity.

Desired velocity uses simulation units per second.

avoidanceActive indicates an active avoidance request.

Commands are movement requests, not direct position
updates.

The engine applies movement constraints.

```cpp
void SimulationEngine::step(
    double dt,
    const std::vector<SteeringCommand>& steeringCommands
);
```

Commands are validated as a batch before the running step. Each applies for
one step to the specified UAV. UAVs without a command follow their planned
paths. A command can temporarily set Evading without changing the target or
communication status. Return-to-home, emergency, and completed flights keep
their existing behavior.

`UAVState` owns flight mode transitions and the return-home order.
`PatrolBehavior` chooses route following or normal steering.
`EvadeBehavior` consumes an active avoidance command for one step.
`ReturnToBaseBehavior` follows the validated route to base when one is
available. The UAV applies the selected motion once using the same physical
limits and world checks.

Core applies maximum speed, turn rate and acceleration to path following and
steering. Heading changes follow the shortest wrapped angle. The acceleration
limit governs changes in speed along the direction of travel.

Mission and return routes carry speed through straight intermediate waypoints
and use a slower, obstacle-checked arc at corners with room to turn. The UAV can
try a tighter arc or stop and turn in place at a blocked corner or reversal. Installing a valid
replacement mission route preserves current velocity, and a changed heading
can require controlled braking. Final arrival still stops at the exact goal.
A missing steering command follows the route. An explicit zero requests
braking. When an aligned speed request changes before a checked corner,
the lowest reachable entry speed is `sqrt(max(0, v² - 2ad))` with distance
`d` to the entry. On the arc, each command limits only its own time step.
Travel includes the acceleration ramp and any time at constant speed.
The remaining part of a step after exiting the arc belongs to the next leg.
At a straight intermediate point, braking can continue onto the next
segment. A stationary aircraft resuming a command along its final route
turns toward the target before moving, as in Navigation's route prediction.
During avoidance, route following
applies only to a straight step before the turn. If the remaining distance
is too short for full braking at the final waypoint, arrival still stops there.

During avoidance, an independent UAV can rejoin the next route leg if it
actually crosses that segment in the forward direction. The connection
must be clear with enough distance left to stop. Core retains the waypoint
sequence for UAVs sharing a current target at the start of the step.
Rejoining never completes a mission or advances a patrol target by itself.

With a planner installed, an active or waiting UAV validates a new manual
target before changing its mission. When space permits, the planner starts at a point
ahead on the current heading, allowing for braking and the turn entry.
The validated approach is part of the route. A failed request leaves the
previous target, route and speed intact.

Core checks each movement segment against the map boundary, obstacles and
no-fly zones. Route following checks the next step plus the stopping
distance when approaching an obstruction. If steering would eliminate
the remaining braking room, the UAV can brake on its previous heading.
When a map edit invalidates a mission and replanning fails, the UAV
brakes if the stopping segment is clear. An obstruction inside that
segment can force an immediate stop. A rejected segment stops translation while allowing the
UAV to turn in place. If a planned route remains blocked for at least half
a second, Core requests a replacement when a planner is available. If this
recovery request fails, Core retains the original mission route and continues
to check each segment. Core makes at most three recovery requests without
movement. Progress, a new target or a map revision resets that budget.
`UAVSnapshot.routeIssue` describes a rejected movement, unsuccessful
route request or a wait for landing clearance. It is separate from
`emergencyReason`.

Compute steering from a consistent world snapshot and pass the same time
step to Navigation and Core.

## 13. Communication Contract

CommStatusUpdate contains a UAV ID and CommStatus.

```cpp
void SimulationEngine::applyCommStatusUpdates(
    const std::vector<CommStatusUpdate>& updates
);
```

The engine validates the full batch before applying it. Unknown or repeated
UAV IDs and invalid communication states are rejected. The updates appear in
the next snapshot without changing flight mode. UAVs omitted from the batch
keep their communication state. Reset restores Disconnected for every UAV.

RelayAssignment contains the relay UAV ID and the
optional assignment target and assigned UAV ID.

Both optional assignment fields must be present for
an active assignment.

Both fields are empty when an assignment is cancelled.

```cpp
void SimulationEngine::applyRelayAssignments(
    const std::vector<RelayAssignment>& assignments
);
```

An active assignment temporarily changes the Relay's target. With an
installed path planner, Core checks the replacement route before accepting
the assignment and stages it until the next simulation step, after that
step's steering has been calculated. A map revision discards the staged
route and triggers a new route check. Staging preserves velocity. For a
direction change Core checks both the braking segment and the connection
from the stopping point to the first waypoint. The Relay brakes on its
current heading before turning. If an intermediate waypoint lies on the
braking segment, Core plans again from a clear point with room to turn
or from the stopping point. It validates that route before staging it.
Cancellation uses the same route checks.
An unreachable replacement leaves the current mission and velocity in place
and reports the reason in `routeIssue`. The snapshot contains
`relayAssignedUavId` for accepted assignments. Cancellation restores the mission
target saved before the first assignment. A manual target replaces an active
assignment. Low-battery return takes priority and clears the assignment.
The engine rejects invalid batches before changing any Relay. Applying an
assignment leaves the UAVs' communication states unchanged.

The Relay power model uses 150 W plus 50 W during an active assignment.
An active assignment affects battery use and the preliminary return energy
estimate used to check the reserve. Ordering a return clears the assignment,
so Core budgets and flies the accepted return route at 150 W. Relay power
depends on the assignment independently of communication status.

Only the engine applies communication status updates
and relay assignments to UAV objects.

## 14. Map Revision Contract

mapRevision starts at zero.

Map geometry or threat cost changes increment
mapRevision.

MapChange contains the complete updated lists of
threats, obstacles and no-fly zones.

`NavigationRuntime::addObstacle` adds a rectangle or circle to the live map.
Its position, dimensions and ID follow the geometry contract. It immediately
invalidates existing routes, and the next running step replans on the updated
map. Reset restores the initial obstacle list.

Target changes request new paths independently.

Formation changes do not increment mapRevision.

Navigation must not unnecessarily calculate new
paths on every simulation tick.

## 15. GUI Integration

The GUI sends live commands to the same `NavigationRuntime` instance that
its simulation timer advances. It renders the `WorldSnapshot` returned by
`NavigationRuntime::getSnapshot()`.

Heading is converted from radians to degrees
when required by Qt.

## 16. Telemetry and Replay

Telemetry reads live `WorldSnapshot` values from the runtime, typically
after a successful simulation step.

TelemetryRecorder stores timestamped snapshots.

During Replay, the application pauses `NavigationRuntime` and renders the
recorded snapshots.

No SQL or database dependencies are allowed.

## 17. Error Handling

Invalid arguments must be rejected.

Unknown UAV IDs must be reported.

Expected navigation failures use PathResult.

Invalid commands must not leave partial state changes.

The GUI handles exceptions from runtime commands and simulation steps so
failures can be reported without terminating the application.

## 18. Git Workflow

Each member develops on a separate feature branch.

Shared interfaces are maintained centrally.

All changes must be built and tested before merging.

Pull Requests are used to integrate tested code
into the main branch.

## 19. Modular CMake Architecture

The project lead maintains the root CMakeLists.txt.
Each member maintains the CMake files of their own modules.

### Module Targets and Ownership

| Module | Target | Source CMake file | Owner |
| --- | --- | --- | --- |
| Shared headers | aerogrid_types | CMakeLists.txt | Member 1 |
| Core and SimulationEngine | aerogrid_core | src/core/CMakeLists.txt | Member 1 |
| Navigation | aerogrid_navigation | src/navigation/CMakeLists.txt | Member 2 |
| NavigationRuntime | aerogrid_navigation_runtime | src/navigation/CMakeLists.txt | Member 2 |
| Scenario IO | aerogrid_io | src/io/CMakeLists.txt | Member 4 |
| Telemetry and Replay | aerogrid_telemetry | src/telemetry/CMakeLists.txt | Member 4 |
| GUI | aerogrid_gui | src/gui/CMakeLists.txt | Member 3 |

Target names must not be changed without coordinating with the project lead.
New source files must be registered in the corresponding module CMake file.
Cross-module dependencies must be coordinated with the project lead.

### Shared Headers and Dependencies

aerogrid_types is an INTERFACE library exposing the include directory.
Modules that use shared headers link aerogrid_types instead of depending
on the Core implementation solely for header access.

The GUI and other consumers of the integrated simulation link
`aerogrid_navigation_runtime`, which links `aerogrid_core` and
`aerogrid_navigation` publicly.

Core and Navigation must remain Qt-independent.
Qt package discovery and dependencies belong inside the modules that need Qt.
Mock implementations must remain separate from production implementations.

### Build Options

Core is always built. Optional modules are disabled by default:

- AEROGRID_BUILD_NAVIGATION
- AEROGRID_BUILD_IO
- AEROGRID_BUILD_TELEMETRY
- AEROGRID_BUILD_GUI

Each member enables their module during CMake configuration.
An enabled module must provide its source CMake file; configuration fails
with an explanatory error if that file has not been implemented yet.

For example, configure a Core-only Debug build with:

```powershell
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
```

To build and test Core and Navigation together, use a separate build
directory.

```powershell
cmake -S . -B build/navigation -G Ninja -DCMAKE_BUILD_TYPE=Debug -DAEROGRID_BUILD_NAVIGATION=ON -DBUILD_TESTING=ON
cmake --build build/navigation
ctest --test-dir build/navigation --output-on-failure
```

### Testing

CTest provides BUILD_TESTING, enabled by default.
Set -DBUILD_TESTING=OFF to build libraries without test executables.

Each module maintains tests/<module>/CMakeLists.txt.
Tests for enabled modules must be registered with add_test().
Executable target names and registered test names must be unique.
Core keeps the test names CoreTest, BatteryTest, SensorTest and InterfacesTest.
Use CTest to run tests; executable locations follow the module build folders.

Tests must pass before merging a module into main.
Build directories must not be committed.
