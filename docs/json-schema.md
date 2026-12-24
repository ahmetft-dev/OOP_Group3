# AeroGrid - JSON Scenario Schema

Version: 1.0
Module: Data, Telemetry and Replay
Owner: Member 4

## 1. Purpose

This document defines the JSON format used for
simulation scenario files.

The JSON format must remain consistent with the
shared C++ data structures and interface contract.

## 2. Shared References

- include/core/Types.h
- include/io/Scenario.h
- docs/interfaces.md

## 3. General Rules

- JSON files describe initial simulation data.
- The simulation uses a two-dimensional coordinate system.
- Time is measured in seconds.
- Battery percentage must be between 0 and 100.
- JSON is not used as a runtime database.
- Shared C++ data structures must not be duplicated.
- No SQL or database dependencies are allowed.

## 4. File Format

- File extension: .json
- Encoding: UTF-8
- Root element: JSON object
- Current schema version: 1

## 5. Data Types

| JSON Type      | C++ Type      |
| -------------- | ------------- |
| Integer        | int           |
| Number         | double        |
| String         | std::string   |
| Boolean        | bool          |
| Array          | std::vector   |
| Object         | struct        |
| Optional value | std::optional |

## 6. General Validation Rules

- Required fields must be present.
- Numeric values must be finite.
- Identifiers must be unique where required.
- Unsupported schema versions must be rejected.
- Invalid JSON must produce a clear error message.
- Invalid input must not modify the current state.

## 7. Shared Data Structures

The Data module uses the existing shared C++ types.

| C++ Type      | Responsibility              |
| ------------- | --------------------------- |
| Scenario      | Initial simulation data     |
| Vec2          | Two-dimensional coordinates |
| UAVSpec       | Initial object properties   |
| UAVSnapshot   | Current object state        |
| WorldSnapshot | Observable simulation state |

## 8. Data Ownership

- Scenario data represents the initial state.
- SimulationEngine owns the live runtime state.
- Telemetry consumers use read-only snapshots.
- Replay must not modify live simulation objects.
- Shared headers must not be modified without
  approval from the project lead.

## 9. JSON Conventions

- Property names use snake_case.
- JSON numbers must be finite.
- Arrays represent collections of objects.
- Optional fields must be explicitly documented.
- Unknown schema versions must be rejected.

## 10. Coordinate Format

Coordinates are represented as JSON objects
containing two numeric properties: x and y.

Example:

```json
{
  "x": 10.0,
  "y": 20.0
}
```

This format corresponds to the shared Vec2 type.

## 11. Scenario Object Schema (Version 1)

### Root Object

| Field          | Type             | Required | Description                                                 |
| -------------- | ---------------- | -------- | ----------------------------------------------------------- |
| `version`      | Integer          | Yes      | Schema version. Must be `1`.                                |
| `seed`         | Integer (`>= 0`) | No       | Optional deterministic RNG seed.                            |
| `map`          | Object           | Yes      | Map dimensions (`width`, `height`, `cell_size`).            |
| `base`         | Object           | Yes      | Ground base station (`position`, `comm_range`).             |
| `uavs`         | Array            | Yes      | Non-empty list of UAV specifications.                       |
| `obstacles`    | Array            | No       | Static obstacles (`ZoneSpec[]`). Defaults to `[]`.          |
| `radar_zones`  | Array            | No       | Threat/radar cost zones (`ThreatZone[]`). Defaults to `[]`. |
| `no_fly_zones` | Array            | No       | Restricted no-fly zones (`ZoneSpec[]`). Defaults to `[]`.   |
| `formation`    | String           | No       | `"None"`, `"V"`, or `"Circle"`. Defaults to `"None"`.       |

### `uavs[]` (`UAVSpec`)

| Field                       | Type              | Required | Description                                            |
| --------------------------- | ----------------- | -------- | ------------------------------------------------------ |
| `id`                        | Integer           | Yes      | Unique UAV identifier.                                 |
| `type`                      | String            | Yes      | `"Recon"`, `"Cargo"`, or `"Relay"`.                    |
| `position`                  | Vec2              | Yes      | Initial `{x, y}` inside map and outside blocked zones. |
| `max_speed`                 | Number (`> 0`)    | Yes      | Maximum speed (m/s).                                   |
| `battery_pct`               | Number (`0..100`) | Yes      | Initial battery percentage.                            |
| `comm_range`                | Number (`> 0`)    | Yes      | Radio communication range.                             |
| `target`                    | Vec2              | Yes      | Target `{x, y}` inside map and outside blocked zones.  |
| `max_turn_rate_rad_per_sec` | Number            | No       | Optional turn rate limit (default `pi`).               |
| `max_acceleration`          | Number            | No       | Optional acceleration limit (default `60.0`).          |
| `payload_weight_kg`         | Number            | No       | Optional cargo mass in kg (default `0.0`).             |
| `patrol_waypoints`          | Vec2[]            | No       | Optional patrol waypoint list (default `[]`).          |
| `sensor_duty`               | Number            | No       | Optional recon sensor duty factor (default `0.0`).     |

### `obstacles[]` and `no_fly_zones[]` (`ZoneSpec`)

- `id` (String, required, unique), `shape` (`"Rectangle"` or `"Circle"`), `position` (`Vec2`).
- For `"Rectangle"`: `width > 0`, `height > 0`.
- For `"Circle"`: `radius > 0`.

### `radar_zones[]` (`ThreatZone`)

- `id` (String, required, unique), `center` (`Vec2`), `radius > 0`, `cost > 0`.

## 12. Complete Valid Example

```json
{
  "version": 1,
  "seed": 101,
  "map": { "width": 800.0, "height": 600.0, "cell_size": 20.0 },
  "base": { "position": { "x": 80.0, "y": 72.0 }, "comm_range": 250.0 },
  "uavs": [
    {
      "id": 1,
      "type": "Recon",
      "position": { "x": 120.0, "y": 140.0 },
      "max_speed": 50.0,
      "battery_pct": 95.0,
      "comm_range": 240.0,
      "target": { "x": 680.0, "y": 480.0 }
    }
  ],
  "obstacles": [
    {
      "id": "obs_1",
      "shape": "Rectangle",
      "position": { "x": 300.0, "y": 220.0 },
      "width": 100.0,
      "height": 80.0,
      "radius": 0.0
    }
  ],
  "radar_zones": [
    {
      "id": "rad_1",
      "center": { "x": 480.0, "y": 300.0 },
      "radius": 80.0,
      "cost": 3.0
    }
  ],
  "no_fly_zones": [],
  "formation": "None"
}
# Generate the 4 official preset scenarios (basic, obstacle_test, swarm_test, demo)
python scripts/generate_scenario.py --generate-presets

# Generate a custom deterministic scenario
python scripts/generate_scenario.py --seed 42 --uav-count 6 --formation V --output data/scenarios/custom.json
```

## 14. Optional Mission Events (mission_events) & Validator CLI

- Optional sequential one-shot target triggers: each event requires unique non-empty 'id', 'when' ('uavId', 'axis': 'x' or 'y', finite 'atLeast' in map bounds), and non-empty 'targets' ('id', 'x', 'y' inside map bounds and outside obstacles/no_fly_zones; radar_zones allowed).
- 5-UAV demo files: data/scenarios/demo_circle_5uav_turn.json and data/scenarios/demo_v_5uav_turn.json.
- CLI validator: python scripts/validate_json.py data/scenarios (returns 0 on success, 1 on missing/invalid files).
