#ifndef CARGO_UAV_H
#define CARGO_UAV_H

#include "core/UAV.h"

class CargoUAV final : public UAV {
public:
    explicit CargoUAV(const UAVSpec& spec);
    UAVType getType() const noexcept override;
    UAVSnapshot getSnapshot() const override;

private:
    double currentPowerWatts() const noexcept override;
    void onMissionTargetChanged(Vec2 target) noexcept override;
    void onMissionArrival() noexcept override;

    CargoDelivery cargo;
};

#endif
