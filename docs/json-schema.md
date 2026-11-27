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
