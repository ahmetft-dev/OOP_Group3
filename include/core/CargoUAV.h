#ifndef CARGO_UAV_H
#define CARGO_UAV_H

#include "core/UAV.h"

class CargoUAV final : public UAV {
public:
    explicit CargoUAV(const UAVSpec& spec);
    UAVType getType() const noexcept override;
};

#endif
