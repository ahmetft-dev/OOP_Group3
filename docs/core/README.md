# Core demo and UML

## Run the demo

From the repository root in PowerShell, configure a C++17 Debug build with
CMake and Ninja.

```powershell
cmake -S . -B build/core-demo -G Ninja -DCMAKE_BUILD_TYPE=Debug -DAEROGRID_BUILD_NAVIGATION=ON -DAEROGRID_BUILD_CORE_DEMO=ON -DBUILD_TESTING=ON
cmake --build build/core-demo
.\build\core-demo\aerogrid_core_demo.exe
ctest --test-dir build/core-demo --output-on-failure
```

The executable runs three in-memory scenarios through `NavigationRuntime`
using fixed 0.05-second simulation steps. It prints each checkpoint and
returns a failing exit status if a checkpoint is missed. CTest runs the
same executable as `CoreDemo`.

| Checkpoint | What to show |
| --- | --- |
| Recon and Cargo | Recon reaches the first patrol point and selects the next. Cargo arrives, releases its payload, and reports delivery. |
| Pause and reset | Pause holds simulation time. Reset restores the original payload and mission. |
| Relay | Navigation assigns the relay, and the disconnected UAV becomes `Relayed`. |
| Return and Emergency | A low-battery UAV displays its route energy and reserve, then stops at base. After reset, adding an obstacle across the return corridor produces an `Emergency` reason. |

For the Core presentation, explain class ownership first, then run the
checkpoints and use the flight-state diagram to explain the final two
outcomes.

## Flight regression and diagnostic trace

From the repository root, use a build with Navigation, IO and tests enabled.
The test scans the full demo in None, V and Circle, the Circle patrol and
three forced closures. It checks each aircraft's own limits at each step.

```powershell
cmake -S . -B build/check -G Ninja -DCMAKE_BUILD_TYPE=Release -DAEROGRID_BUILD_NAVIGATION=ON -DAEROGRID_BUILD_IO=ON
cmake --build build/check --target core_flight_test
ctest --test-dir build/check -R '^CoreFlightTest$' -V
./build/check/core_flight_test.exe build/check/flight.csv
```

The CSV is opt-in. Each row uses the command sent for the step and the
state at its end. A blank request means route following, zero means an
explicit brake. Angles are radians. Formation and mode use the enum order
in the shared `core/Types.h`. The entry and exit columns describe the
cached arc. Arrival, safety and unexpected speed changes are distinct.
Only the injected closure tick with a recorded reason can qualify for the
safety exception. See [the contract](../interfaces.md) for interactive
placement checks and the handling of authoritative map changes.

`UAVTest` also covers a short collinear join under a lower speed request
and the release of avoidance from rest on the final leg. In the live
closure test the aircraft can resume on a clear detour after stopping.

## UML class diagrams

### Core and runtime ownership

```mermaid
classDiagram
    class NavigationRuntime {
        +step(double dt) void
        +getSnapshot() WorldSnapshot
        +formationStatus() const FormationStatus&
        +setTarget(int uavId, Vec2 target) void
    }
    class SimulationEngine {
        +start()
        +pause()
        +reset()
        +step(double dt) void
        +step(double dt, const vector~SteeringCommand~& steeringCommands) void
        +zoneEditIssue(const ZoneSpec& zone) optional~string~
        +getSnapshot() WorldSnapshot
    }
    class SimEntity {
        <<abstract>>
        +getId() int
        +getPosition() Vec2
        +update(double dt) void*
        #setPosition(const Vec2& position) void
    }
    class UAV {
        <<abstract>>
        +getType() UAVType*
        +stepFlight(double dt, const SteeringCommand* steering, const MovementCheck& allowsMovement, bool sharedTarget) void
        +getSnapshot() UAVSnapshot
        +estimateReturnEnergy(const vector~Vec2~& waypoints, const MovementCheck& allowsMovement) optional~ReturnEnergyEstimate~
        #currentPowerWatts() double
    }
    class UAVState {
        +mode() FlightMode
        +hasReturnOrder() bool
        +assignRoute(FlightMode routeMode, bool hasWaypoints) void
        +orderReturnHome(bool atBase) void
        +enterEmergency(string reason) void
    }
    NavigationRuntime *-- SimulationEngine
    NavigationRuntime *-- NavigationService
    SimulationEngine "1" *-- "0..*" UAV : owns
    SimEntity <|-- UAV
    UAV <|-- ReconUAV
    UAV <|-- CargoUAV
    UAV <|-- RelayUAV
    UAV *-- Battery
    UAV *-- GpsSensor
    UAV *-- CommTransceiver
    UAV *-- UAVState
    SimulationEngine ..> WorldSnapshot : returns by value
    NavigationRuntime ..> WorldSnapshot
    WorldSnapshot "1" *-- "0..*" UAVSnapshot
```

The three concrete UAV types share movement and battery mechanics. Virtual
power calculations account for Recon sensor duty, Cargo payload, and Relay
assignment. The engine owns live UAV instances and exports snapshot copies
to consumers. `UAVSnapshot`, `WorldSnapshot`, `Scenario` and the navigation
commands are shared module contracts. The runtime owns the service and
engine. Planning and formation membership belong to Navigation.

### Flight behavior strategies

```mermaid
classDiagram
    class FlightBehavior {
        <<interface>>
        +computeDesiredMotion(const SteeringCommand* steering) FlightMotion*
    }
    UAV ..> FlightBehavior : selects
    FlightBehavior <|-- PatrolBehavior
    FlightBehavior <|-- EvadeBehavior
    FlightBehavior <|-- ReturnToBaseBehavior
    FlightBehavior ..> FlightMotion : produces
```

`UAVState` controls the flight mode and the latched return order.
`FlightBehavior` chooses motion. The UAV applies that motion with the same
speed, turn, acceleration, and map constraints.

## UML flight-state diagram

```mermaid
stateDiagram-v2
    state InitialCharge <<choice>>
    [*] --> InitialCharge
    InitialCharge --> Idle : charge available
    InitialCharge --> Emergency : empty initial battery
    Idle --> FollowingRoute : mission route installed
    Idle --> Completed : already at mission goal
    FollowingRoute --> Idle : route invalidated
    Idle --> Evading : avoidance command
    FollowingRoute --> Evading : avoidance command
    Evading --> FollowingRoute : avoidance ends with a route
    Evading --> Idle : avoidance ends with no route
    FollowingRoute --> Completed : mission waypoint sequence ends
    Evading --> Completed : mission goal reached
    Completed --> Idle : new mission target or next patrol leg
    Idle --> ReturningHome : return threshold reached
    FollowingRoute --> ReturningHome : return threshold reached
    Evading --> ReturningHome : return threshold reached
    Completed --> ReturningHome : return threshold reached
    ReturningHome --> Completed : arrived at base
    ReturningHome --> Emergency : return unavailable or energy insufficient
```

Battery depletion also triggers `Emergency` during a mission. A UAV can
complete an ordered return immediately if it is already at base. After
base arrival the return order stays latched until reset.
`CommStatus` is independent of these transitions.

## Member 1 handoff

| Requirement | Verification |
| --- | --- |
| Abstract UAV, three concrete mission types, and component ownership | UML above and [UAV type tests](../../tests/core/UAVTypesTest.cpp) |
| Waypoint motion, rotation and acceleration limits, and battery behavior | [UAV tests](../../tests/core/UAVTest.cpp) and [battery tests](../../tests/core/BatteryTest.cpp) |
| Flight states, return budgeting, Emergency reasons, and snapshot copies | [Simulation engine tests](../../tests/core/SimulationEngineTest.cpp) |
| Core integration with route planning and relay coordination | [Navigation runtime tests](../../tests/navigation/NavigationRuntimeTest.cpp) and [Core demo](../../examples/core_demo.cpp) |
| Team acceptance with validated JSON, live Qt map, and telemetry and replay | Pending integration with GUI and Data. See the [interface contract](../interfaces.md). |
