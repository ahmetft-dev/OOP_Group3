#ifndef UAV_STATE_H
#define UAV_STATE_H

#include "core/Types.h"

class UAVState {
public:
    FlightMode mode() const noexcept { return flightMode; }
    bool hasReturnOrder() const noexcept { return returnOrdered; }
    bool isStopped() const noexcept;
    bool acceptsSteering() const noexcept;

    void changeTarget() noexcept;
    void assignRoute(FlightMode routeMode, bool hasWaypoints) noexcept;
    void clearRoute() noexcept;
    void completeRoute() noexcept;
    void finishSteering(bool hasRoute, bool avoidanceActive) noexcept;
    void resumeRoute(bool hasRoute) noexcept;
    void orderReturnHome(bool atBase) noexcept;
    void depleteBattery() noexcept;
    void requestMode(FlightMode mode) noexcept;

private:
    bool hasReturnedHome() const noexcept;
    void transitionTo(FlightMode nextMode) noexcept;

    FlightMode flightMode = FlightMode::Idle;
    bool returnOrdered = false;
};

#endif
