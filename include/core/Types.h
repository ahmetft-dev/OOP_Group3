#ifndef TYPES_H
#define TYPES_H

#include <cmath>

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

#endif