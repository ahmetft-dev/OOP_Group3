#ifndef UAV_H
#define UAV_H

#include "core/Battery.h"
#include "core/CommTransceiver.h"
#include "core/GpsSensor.h"
#include "core/SimEntity.h"

#include <cstddef>

struct UAVSpec;

class UAV : public SimEntity {
public:
    virtual UAVType getType() const noexcept = 0;

    void update(double dt) override;
    void updateAlongPath(double dt);
    UAVSnapshot getSnapshot() const;
    Vec2 getGpsPosition() const;
    Vec2 getTarget() const noexcept;
    FlightMode getFlightMode() const noexcept;
    bool needsBatteryReturn() const;

    void setVelocity(Vec2 newVelocity);
    void setTarget(Vec2 newTarget);
    void setPlannedPath(std::vector<Vec2> remainingWaypoints, FlightMode routeMode = FlightMode::FollowingRoute);
    void clearPlannedPath() noexcept;
    void setFlightMode(FlightMode newMode) noexcept;
    void setCommStatus(CommStatus newStatus) noexcept;

protected:
    UAV(const UAVSpec& spec, double batteryCapacityWh, double powerDrawWatts = 0.0);
    void consumeEnergyWh(double amount);

private:
    double poweredTime(double dt) const noexcept;
    void consumeEnergyForStep(double dt);

    Battery battery;
    double powerWhPerSecond;
    GpsSensor gps;
    CommTransceiver transceiver;
    double maxSpeed;
    Vec2 target;
    Vec2 velocity;
    double headingRad = 0.0;
    FlightMode flightMode = FlightMode::Idle;
    CommStatus commStatus = CommStatus::Disconnected;
    std::vector<Vec2> plannedPath;
    std::size_t nextWaypoint = 0;
};

#endif
