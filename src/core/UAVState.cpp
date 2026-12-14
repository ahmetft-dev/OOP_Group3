#include "core/UAVState.h"

#include <utility>

bool UAVState::hasReturnedHome() const noexcept {
    return returnOrdered && flightMode == FlightMode::Completed;
}

bool UAVState::isStopped() const noexcept {
    return flightMode == FlightMode::Emergency || hasReturnedHome();
}

bool UAVState::acceptsSteering() const noexcept {
    return !returnOrdered && flightMode != FlightMode::Completed && flightMode != FlightMode::Emergency;
}

bool UAVState::canOrderReturnHome() const noexcept {
    return !returnOrdered && !isStopped();
}

FlightMode UAVState::previewReturnHome(bool atBase) const noexcept {
    if (!canOrderReturnHome()) {
        return flightMode;
    }
    return atBase ? FlightMode::Completed : FlightMode::ReturningHome;
}

std::string_view UAVState::emergencyReason() const noexcept {
    if (flightMode != FlightMode::Emergency) {
        return {};
    }
    if (!emergencyDetail.empty()) {
        return emergencyDetail;
    }
    return batteryDepleted ? "Battery depleted." : "Emergency flight mode requested.";
}

void UAVState::changeTarget() noexcept {
    if (flightMode == FlightMode::Completed) {
        transitionTo(FlightMode::Idle);
    }
}

void UAVState::assignRoute(FlightMode routeMode, bool hasWaypoints) noexcept {
    if (routeMode == FlightMode::ReturningHome && !returnOrdered) {
        orderReturnHome(!hasWaypoints);
    } else if (hasWaypoints) {
        transitionTo(returnOrdered ? FlightMode::ReturningHome : routeMode);
    } else {
        completeRoute();
    }
}

void UAVState::clearRoute() noexcept {
    if (flightMode == FlightMode::FollowingRoute) {
        transitionTo(FlightMode::Idle);
    }
}

void UAVState::completeRoute() noexcept {
    transitionTo(FlightMode::Completed);
}

void UAVState::finishSteering(bool hasRoute, bool avoidanceActive) noexcept {
    if (acceptsSteering()) {
        transitionTo(avoidanceActive ? FlightMode::Evading :
            (hasRoute ? FlightMode::FollowingRoute : FlightMode::Idle));
    }
}

void UAVState::resumeRoute(bool hasRoute) noexcept {
    if (flightMode == FlightMode::Evading) {
        finishSteering(hasRoute, false);
    }
}

void UAVState::orderReturnHome(bool atBase) noexcept {
    if (canOrderReturnHome()) {
        transitionTo(previewReturnHome(atBase));
        returnOrdered = true;
    }
}

void UAVState::enterEmergency(std::string reason) noexcept {
    if (!isStopped()) {
        emergencyDetail = std::move(reason);
        transitionTo(FlightMode::Emergency);
    }
}

void UAVState::depleteBattery() noexcept {
    if (!isStopped()) {
        batteryDepleted = true;
        transitionTo(FlightMode::Emergency);
    }
}

void UAVState::requestMode(FlightMode mode) noexcept {
    if (mode == FlightMode::ReturningHome) {
        orderReturnHome(false);
    } else if (!returnOrdered || mode == FlightMode::Emergency) {
        transitionTo(mode);
    }
}

void UAVState::transitionTo(FlightMode nextMode) noexcept {
    if (!isStopped()) {
        flightMode = nextMode;
    }
}
