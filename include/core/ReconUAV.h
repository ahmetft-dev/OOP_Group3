#ifndef RECON_UAV_H
#define RECON_UAV_H

#include "core/UAV.h"

class ReconUAV final : public UAV {
public:
    explicit ReconUAV(const UAVSpec& spec);
    UAVType getType() const noexcept override;
    UAVSnapshot getSnapshot() const override;

private:
    double currentPowerWatts() const noexcept override;
    void onMissionTargetChanged(Vec2) noexcept override;
    std::optional<Vec2> selectNextMissionTarget() noexcept override;

    std::vector<Vec2> patrolWaypoints;
    ReconStatus recon;
};

#endif
