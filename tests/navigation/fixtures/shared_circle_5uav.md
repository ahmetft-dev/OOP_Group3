# JSON-backed shared Circle acceptance (Navigation fixture)

This JSON file is a **valid AeroGrid initial scenario**. It reproduces the exact
five-Recon formation and start positions from `SharedCircleMissionTest.cpp`.

The current `Scenario`/`ScenarioLoader` JSON contract has no timed mission
changes or conditional events. Therefore the test runner loads the fixture
using `ScenarioLoader` and uses `NavigationRuntime::setTarget()` for the
remaining mission events. These are explicit **test inputs**, not undocumented
JSON keys:

1. All 5 aircraft fly east toward `(1050, 400)` in Circle formation.
2. When UAV 1 crosses `x >= 680`, set a shared northbound goal `(720, 1100)`.
3. When UAV 1 crosses `y >= 755`, split into individual destinations:
   - UAV 1: `(1150, 990)`
   - UAV 2: `(1010, 1100)`
   - UAV 3: `(850, 1100)`
   - UAV 4: `(630, 1130)`
   - UAV 5: `(500, 990)`

`SharedCircleMissionTest` records the actual selected/applied formation,
turn, pairwise separation and completion times. The external Python driver
also writes `phase3-pair-minima.csv` and `phase3-goal-times.csv` to the
user's `~/Desktop/aerogrid-navigation-check` folder.

**Limitations:** no obstacle/active Relay is simulated in this JSON fixture.
Relay exclusion is checked in `NavigationServiceTest.cpp` separately. The
Data team can copy/adapt this initial scenario, but an extended scenario schema
would be needed to store the timed goal changes natively in JSON.
