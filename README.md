# AeroGrid – UAV Swarm Mission Planning and Collision Avoidance Simulator

**CENG 201 – Object Oriented Programming | Group 3**

## Group Members

| Student ID | Name |
|---|---|
| 24050111002 | Emre Karacan |
| 24050111024 | Ahmet Faruk Türkoğlu |
| 24050111031 | Enes Aymak |
| 24050111050 | Arda Kılıç |

## Project Overview

AeroGrid is a C++ desktop application designed to simulate multiple autonomous Unmanned Aerial Vehicles (UAVs) operating together on a two-dimensional tactical map.

The project aims to demonstrate object-oriented programming concepts through UAV mission planning, coordinated movement, obstacle avoidance, collision prevention, and dynamic route adjustments.

## Features

- Multiple UAV types: reconnaissance, cargo, and communication relay
- Interactive 2D map with mission waypoints, obstacles, no-fly zones, and radar threat areas
- Route planning and replanning when map conditions change
- Swarm coordination and collision avoidance
- Battery monitoring and return-to-home behavior
- Communication range monitoring and relay UAV support
- Real-time telemetry, mission logging, and replay

## Technologies

- **Language:** C++
- **GUI:** Qt Widgets
- **Visualization:** QGraphicsScene / QGraphicsView, Qt Charts
- **Algorithms:** A* pathfinding and swarm coordination
- **Data Storage:** JSON File
- **Programming Concepts:** Inheritance, polymorphism, abstraction, composition, and encapsulation

## Repository Purpose

**CENG 201 Group 3** maintains the simulator, automated tests and project documentation here.

## Project Status

The Qt desktop application loads JSON scenarios, runs missions, displays
telemetry and replays recorded frames in memory. The console demo exercises
the flight engine and Navigation without Qt. Integration checks cover
formation changes, dynamic obstacles, returns to base and replay.

## Build and run

Use CMake 3.16 or later, a C++17 compiler and Ninja. The GUI requires Qt 6
Widgets and Charts. GUI tests also require Qt Test. Use a matching Qt kit
on your PATH and set `CMAKE_PREFIX_PATH` if CMake cannot find Qt.

```powershell
cmake -S . -B build/desktop -G Ninja -DCMAKE_BUILD_TYPE=Release -DAEROGRID_BUILD_GUI=ON -DAEROGRID_BUILD_CORE_DEMO=ON
cmake --build build/desktop
ctest --test-dir build/desktop --output-on-failure
./build/desktop/app/bin/Release/aerogrid_app.exe
```

GUI builds enable Navigation, IO and Telemetry. To build only the desktop
app and its dependencies, configure with `-DBUILD_TESTING=OFF` and build
the `aerogrid_app` target. Keep the generated `data/scenarios` directory
in the build tree. Qt runtime libraries and platform plugins must be available.

See the [Core demo and UML](docs/core/README.md) for build commands,
demo checkpoints, and diagrams of the implemented architecture.
