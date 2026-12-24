#ifndef TYPES_H
#define TYPES_H

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>
#include <string>

// ==================== VECTOR ====================

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    Vec2 operator+(const Vec2& other) const {
        return {x + other.x, y + other.y};
    }

    Vec2 operator-(const Vec2& other) const {
        return {x - other.x, y - other.y};
    }

    Vec2 operator*(double scalar) const {
        return {x * scalar, y * scalar};
    }

    Vec2& operator+=(const Vec2& other) {
        x += other.x;
        y += other.y;
        return *this;
    }

    double length() const {
        return std::hypot(x, y);
    }

    double distanceTo(const Vec2& other) const {
        return (*this - other).length();
    }

    Vec2 normalized() const {
        double len = length();

        if (len == 0.0)
            return {0.0, 0.0};

        return {x / len, y / len};
    }
};

// ==================== ENUMS ====================

enum class UAVType {
    Recon,
    Cargo,
    Relay
};

enum class FlightMode {
    Idle,
    FollowingRoute,
    Evading,
    ReturningHome,
    Completed,
    Emergency
};

enum class CommStatus {
    Connected,
    Relayed,
    Disconnected
};

enum class FormationType {
    None,
    V,
    Circle
};

enum class ZoneShape {
    Rectangle,
    Circle
};

// ==================== WORLD TYPES ====================

struct MapSpec {
    double width = 800.0;
    double height = 600.0;
    double cellSize = 20.0;
};

struct BaseSpec {
    Vec2 position;
    double commRange = 250.0;
};

struct ZoneSpec {
    std::string id;
    ZoneShape shape = ZoneShape::Rectangle;

    Vec2 position;

    double width = 0.0;
    double height = 0.0;
    double radius = 0.0;
};

struct ThreatZone {
    std::string id;
    Vec2 center;

    double radius = 0.0;
    double cost = 0.0;
};

// ==================== UAV SNAPSHOT ====================

struct ReturnEnergyEstimate {
    double requiredWh = 0.0;
    double reserveWh = 0.0;
};

struct CargoDelivery {
    double payloadWeightKg = 0.0;
    Vec2 deliveryPoint;
    bool delivered = false;
};

struct ReconStatus {
    double sensorDuty = 0.0;
    std::optional<std::size_t> patrolWaypointIndex;
};

struct UAVSnapshot {
    int id = 0;

    UAVType type = UAVType::Recon;

    Vec2 position;

    double headingRad = 0.0;
    double speed = 0.0;
    double altitude = 0.0;
    double batteryPct = 100.0;

    FlightMode flightMode = FlightMode::Idle;
    CommStatus commStatus = CommStatus::Disconnected;

    std::vector<Vec2> plannedPath;

    Vec2 velocity;
    Vec2 target;

    double maxSpeed = 0.0;
    double commRange = 0.0;
    std::optional<int> relayAssignedUavId;
    std::optional<ReturnEnergyEstimate> returnEnergy;
    std::optional<std::string> emergencyReason;
    std::optional<CargoDelivery> cargo;
    std::optional<ReconStatus> recon;
    std::optional<std::string> routeIssue;
    bool landedAtBase = false;
};

// ==================== WORLD SNAPSHOT ====================

struct WorldSnapshot {
    double simTimeSec = 0.0;
    int mapRevision = 0;

    std::vector<UAVSnapshot> uavs;
    std::vector<ThreatZone> threats;

    MapSpec map;
    BaseSpec base;

    std::vector<ZoneSpec> obstacles;
    std::vector<ZoneSpec> noFlyZones;

    FormationType formation = FormationType::None;

    bool running = false;
};

#endif
