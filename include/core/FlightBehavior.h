#ifndef FLIGHT_BEHAVIOR_H
#define FLIGHT_BEHAVIOR_H

#include "core/Types.h"

struct SteeringCommand;

enum class FlightMotionKind {
    FollowRoute,
    Steer,
    Evade
};

struct FlightMotion {
    FlightMotionKind kind = FlightMotionKind::FollowRoute;
    Vec2 desiredVelocity;
};

class FlightBehavior {
public:
    virtual ~FlightBehavior() = default;
    virtual FlightMotion computeDesiredMotion(const SteeringCommand* steering) const noexcept = 0;
};

class PatrolBehavior final : public FlightBehavior {
public:
    FlightMotion computeDesiredMotion(const SteeringCommand* steering) const noexcept override;
};

class EvadeBehavior final : public FlightBehavior {
public:
    FlightMotion computeDesiredMotion(const SteeringCommand* steering) const noexcept override;
};

class ReturnToBaseBehavior final : public FlightBehavior {
public:
    FlightMotion computeDesiredMotion(const SteeringCommand* steering) const noexcept override;
};

#endif
