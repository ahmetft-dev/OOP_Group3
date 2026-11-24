# AeroGrid - Interface Contract

Version: 1.0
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

The GUI timer calls SimulationEngine::step(dt).

Paused simulations must not advance simulation time.

Non-positive or non-finite time steps are invalid.

## 5. Runtime Ownership

SimulationEngine is the single owner of runtime state.

Only the Core module may modify real UAV objects.

Navigation produces calculated results and commands.

GUI reads snapshots and sends commands to the engine.

Telemetry and Replay must not modify live UAV objects.

## 6. Scenario Contract

Scenario describes the initial simulation state.

ScenarioLoader reads and validates JSON files.

The validated Scenario is passed to SimulationEngine.

UAVSpec contains initial UAV parameters.

UAVSnapshot contains current UAV data.

JSON is not used as a live runtime database.

MapSpec defaults are example configuration values,
not replacements for missing required JSON fields.

Base communication range defaults to 250 units.
An optional JSON base.comm_range can override it.

## 7. Geometry Contract

Map coordinates must remain inside map boundaries.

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

The initial obstacle schema supports rectangles.

Zone IDs must be unique within the world.

## 8. Snapshot Contract

WorldSnapshot represents a complete observable
simulation state at simTimeSec.

SimulationEngine::getSnapshot() returns a value copy.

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

```cpp
explicit SimulationEngine(const Scenario& scenario);

void start();
void pause();
void reset();

bool isRunning() const;

void step(double dt);

void setTarget(int uavId, Vec2 target);

void addThreat(const ThreatZone& threat);

void addNoFlyZone(const ZoneSpec& zone);

void changeFormation(FormationType formation);

WorldSnapshot getSnapshot() const;
```

reset() restores the initial Scenario and resets
simulation time and map revision.

## 10. NavigationService API

```cpp
void configureFromScenario(const Scenario& scenario);

PathResult planPath(Vec2 start, Vec2 goal);

void onMapChanged(const MapChange& change);

std::vector<SteeringCommand> computeSteering(
    const WorldSnapshot& world
);

std::vector<CommStatusUpdate> analyzeConnections(
    const WorldSnapshot& world
);

std::vector<RelayAssignment> assignRelayTargets(
    const WorldSnapshot& world
);
```

NavigationService must not modify UAV positions.

## 11. PathResult Contract

For successful results:

- success is true.
- waypoints contains a valid path.
- Start and goal are included.
- reason is empty.

For unsuccessful results:

- success is false.
- waypoints is empty.
- reason contains an explanation.

If start equals goal, a one-point successful path
is valid.

The engine must not follow an invalidated old path.

## 12. Steering Contract

SteeringCommand contains a UAV ID and desired velocity.

Desired velocity uses simulation units per second.

avoidanceActive indicates an active avoidance request.

Commands are movement requests, not direct position
updates.

The engine applies movement constraints.

Steering calculations should use a consistent world
snapshot for all UAVs in a simulation step.

## 13. Communication Contract

CommStatusUpdate contains a UAV ID and CommStatus.

RelayAssignment contains the relay UAV ID and the
optional assignment target and assigned UAV ID.

Both optional assignment fields must be present for
an active assignment.

Both fields are empty when an assignment is cancelled.

Only the engine applies communication status updates
and relay assignments to UAV objects.

## 14. Map Revision Contract

mapRevision starts at zero.

Map geometry or threat cost changes increment
mapRevision.

MapChange contains the complete updated lists of
threats, obstacles and no-fly zones.

Target changes request new paths independently.

Formation changes do not increment mapRevision.

Navigation must not unnecessarily calculate new
paths on every simulation tick.

## 15. GUI Integration

GUI sends commands using the SimulationEngine API.

GUI reads WorldSnapshot for rendering.

GUI must not update real UAV positions.

Heading is converted from radians to degrees
when required by Qt.

## 16. Telemetry and Replay

Telemetry reads WorldSnapshot.

ScenarioLoader provides a validated Scenario.

TelemetryRecorder stores timestamped snapshots.

Replay displays recorded snapshots without modifying
live simulation objects.

Live simulation steps are paused during Replay.

No SQL or database dependencies are allowed.

## 17. Error Handling

Invalid arguments must be rejected.

Unknown UAV IDs must be reported.

Expected navigation failures use PathResult.

Invalid commands must not leave partial state changes.

Runtime failures must be handled without terminating
the GUI application unexpectedly.

## 18. Git Workflow

Each member develops on a separate feature branch.

Shared interfaces are maintained centrally.

All changes must be built and tested before merging.

Pull Requests are used to integrate tested code
into the main branch.