#ifndef RELAY_UAV_H
#define RELAY_UAV_H

#include "core/UAV.h"

class RelayUAV final : public UAV {
public:
    explicit RelayUAV(const UAVSpec& spec);
    UAVType getType() const noexcept override;
};

#endif
