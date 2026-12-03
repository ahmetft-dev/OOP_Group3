#ifndef RECON_UAV_H
#define RECON_UAV_H

#include "core/UAV.h"

class ReconUAV final : public UAV {
public:
    explicit ReconUAV(const UAVSpec& spec);
    UAVType getType() const noexcept override;
};

#endif
