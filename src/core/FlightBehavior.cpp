#include "core/FlightBehavior.h"
#include "navigation/NavigationTypes.h"

FlightMotion PatrolBehavior::computeDesiredMotion(const SteeringCommand* steering) const noexcept {
    if (steering) {
        return {FlightMotionKind::Steer, steering->desiredVelocity};
    }
    return {};
}

FlightMotion EvadeBehavior::computeDesiredMotion(const SteeringCommand* steering) const noexcept {
    if (steering) {
        return {FlightMotionKind::Evade, steering->desiredVelocity};
    }
    return {};
}

FlightMotion ReturnToBaseBehavior::computeDesiredMotion(const SteeringCommand*) const noexcept {
    // The active route is supplied by the planner for the base target.
    return {};
}
