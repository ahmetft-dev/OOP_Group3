#ifndef SCENARIO_VALIDATOR_H
#define SCENARIO_VALIDATOR_H

#include "io/Scenario.h"

#include <string>
#include <vector>

class ScenarioValidator
{
public:
    explicit ScenarioValidator(int supportedVersion = 1);

    bool validateVersion(int version) const;
    std::vector<std::string> validate(const Scenario &scenario) const;

private:
    void validateMapAndBase(const Scenario &scenario, std::vector<std::string> &errors) const;
    void validateZones(const std::vector<ZoneSpec> &zones,
                       const std::string &label,
                       std::vector<std::string> &errors) const;
    void validateThreats(const Scenario &scenario, std::vector<std::string> &errors) const;
    void validateUavs(const Scenario &scenario, std::vector<std::string> &errors) const;
    void validateMissionEvents(const Scenario &scenario, std::vector<std::string> &errors) const;

    bool isInsideMap(const Vec2 &point, const MapSpec &map) const;
    bool isPointInZone(const Vec2 &point, const ZoneSpec &zone) const;
    bool isPointBlocked(const Vec2 &point, const Scenario &scenario) const;

    int supportedVersion_;
};

#endif