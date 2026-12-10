#ifndef FORMATION_CONTROLLER_H
#define  FORMATION_CONTROLLER_H

#include "core/Types.h"
#include <vector>

struct FormationTarget
{
    int uavId = 0;
    Vec2 position;
};

class FormationController {
public:
    explicit FormationController(double spacing = 30.0);

    std::vector<FormationTarget> calculateTargets(const WorldSnapshot& world, int leaderId, FormationType formation) const;
private:
    double spacing_;
};

#endif