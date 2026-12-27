#ifndef UAV_H
#define UAV_H

#include "core/Battery.h"
#include "core/CommTransceiver.h"
#include "core/GpsSensor.h"
#include "core/SimEntity.h"
#include "core/UAVState.h"

#include <cstddef>
#include <functional>

struct UAVSpec;
struct SteeringCommand;

class UAV : public SimEntity {
public:
    using MovementCheck = std::function<bool(Vec2, Vec2)>;

    virtual UAVType getType() const noexcept = 0;

    void update(double dt) override;
    void stepFlight(double dt, const SteeringCommand* steering, const MovementCheck& allowsMovement,
                    bool sharedTarget = false);
    bool advanceMission() noexcept;
    void updateAlongPath(double dt, const MovementCheck& allowsMovement = {});
    void updateWithSteering(double dt, Vec2 desiredVelocity, bool avoidanceActive, const MovementCheck& allowsMovement,
                            bool sharedTarget = false);
    virtual UAVSnapshot getSnapshot() const;
    Vec2 getGpsPosition() const;
    Vec2 getTarget() const noexcept;
    FlightMode getFlightMode() const noexcept;
    bool needsBatteryReturn(const std::optional<ReturnEnergyEstimate>& estimate = std::nullopt) const;
    std::optional<ReturnEnergyEstimate> estimateReturnEnergy(
        const std::vector<Vec2>& waypoints, const MovementCheck& allowsMovement = {}) const;
    bool hasEnergyForReturn(const ReturnEnergyEstimate& estimate) const noexcept;
    bool hasReturnOrder() const noexcept;
    bool acceptsRoute() const noexcept;
    bool canCarryVelocityInto(const std::vector<Vec2>& waypoints) const noexcept;
    Vec2 brakingPosition() const noexcept;
    Vec2 transitionWaypoint() const noexcept;
    bool hasPlannedRoute() const noexcept { return !plannedPath.empty(); }
    bool wasMovementBlocked() const noexcept { return movementBlocked; }
    FlightMode previewReturnHome(Vec2 base) const noexcept;

    void setVelocity(Vec2 newVelocity);
    void setTarget(Vec2 newTarget, bool preserveVelocity = false);
    void setPlannedPath(std::vector<Vec2> remainingWaypoints, FlightMode routeMode = FlightMode::FollowingRoute);
    void clearPlannedPath(bool preserveVelocity = false) noexcept;
    void setFlightMode(FlightMode newMode) noexcept;
    void setCommStatus(CommStatus newStatus) noexcept;
    void orderReturnHome(Vec2 base);
    void enterEmergency(std::string reason) noexcept;

protected:
    UAV(const UAVSpec& spec, double batteryCapacityWh, double powerDrawWatts = 0.0);
    void consumeEnergyWh(double amount);
    virtual double currentPowerWatts() const noexcept;
    virtual void onMissionTargetChanged(Vec2) noexcept {}
    virtual void onMissionArrival() noexcept {}
    virtual std::optional<Vec2> selectNextMissionTarget() noexcept { return std::nullopt; }

private:
    friend struct CoreFlightProbe;

    struct RouteTurn {
        Vec2 entry;
        Vec2 exit;
        double entryHeading;
        double sweep;
        double radius;
        double speed;
        double progress = 0.0;
        bool entered = false;

        Vec2 pointAt(double angle) const noexcept;
    };

    struct RouteCorner {
        double arrivalSpeed = 0.0;
        std::optional<RouteTurn> turn;
    };

    struct RouteMotion {
        Vec2 position;
        Vec2 velocity;
        double heading;
        std::size_t waypoint = 0;
        std::optional<RouteCorner> corner;
        bool blocked = false;
    };

    std::optional<RouteTurn> planTurn(Vec2 position, Vec2 waypoint, Vec2 next,
                                      double speed, double speedLimit, const MovementCheck& allowsMovement) const;
    double advanceRoute(RouteMotion& motion, const std::vector<Vec2>& waypoints, double duration,
                        double speedLimit, const MovementCheck& allowsMovement) const;
    void followRoute(double dt, double speedLimit, const MovementCheck& allowsMovement);
    Vec2 limitVelocity(Vec2 desiredVelocity) const;
    void changeMissionTarget(Vec2 newTarget, bool preserveVelocity = false) noexcept;
    void discardPath(bool preserveVelocity = false) noexcept;
    void completePath(double dt, double arrivalTime);
    double energyRateWhPerSecond() const noexcept;
    double poweredTime(double dt) const noexcept;
    void consumeEnergyForStep(double dt);

    Battery battery;
    double basePowerWatts;
    GpsSensor gps;
    CommTransceiver transceiver;
    double maxSpeed;
    double maxTurnRateRadPerSec;
    double maxAcceleration;
    Vec2 target;
    Vec2 velocity;
    double headingRad = 0.0;
    UAVState flightState;
    CommStatus commStatus = CommStatus::Disconnected;
    std::vector<Vec2> plannedPath;
    std::size_t nextWaypoint = 0;
    std::optional<RouteCorner> routeCorner;
    bool movementBlocked = false;
};

#endif
