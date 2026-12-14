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

## Planned Features

- Multiple UAV types: reconnaissance, cargo, and communication relay
- Interactive 2D map with mission waypoints, obstacles, no-fly zones, and radar threat areas
- Route planning and replanning when map conditions change
- Swarm coordination and collision avoidance
- Battery monitoring and return-to-home behavior
- Communication range monitoring and relay UAV support
- Real-time telemetry, mission logging, and replay

## Planned Technologies

- **Language:** C++
- **GUI:** Qt Widgets
- **Visualization:** QGraphicsScene / QGraphicsView, Qt Charts
- **Algorithms:** A* pathfinding and swarm coordination
- **Data Storage:** JSON File
- **Programming Concepts:** Inheritance, polymorphism, abstraction, composition, and encapsulation

## Repository Purpose

This private repository is used by **CENG 201 Group 3** to collaborate on the AeroGrid project, maintain source code and documentation, track development, and record individual contributions.

## Project Status

Core and Navigation include a runnable console demo. The Qt GUI, scenario
loading, and telemetry and replay remain team integration milestones.

See the [Core demo and UML](docs/core/README.md) for build commands,
demo checkpoints, and diagrams of the implemented architecture.
