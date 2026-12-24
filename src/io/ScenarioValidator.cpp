#include "io/ScenarioValidator.h"

#include <cmath>
#include <unordered_set>

namespace
{

    bool isFiniteVec(const Vec2 &v)
    {
        return std::isfinite(v.x) && std::isfinite(v.y);
    }

} // namespace

ScenarioValidator::ScenarioValidator(int supportedVersion)
    : supportedVersion_(supportedVersion) {}

bool ScenarioValidator::validateVersion(int version) const
{
    return version == supportedVersion_;
}

std::vector<std::string> ScenarioValidator::validate(const Scenario &scenario) const
{
    std::vector<std::string> errors;

    if (!validateVersion(scenario.version))
    {
        errors.push_back("Unsupported scenario version: " + std::to_string(scenario.version));
    }

    validateMapAndBase(scenario, errors);
    validateZones(scenario.obstacles, "obstacle", errors);
    validateZones(scenario.noFlyZones, "no_fly_zone", errors);
    validateThreats(scenario, errors);
    validateUavs(scenario, errors);
    validateMissionEvents(scenario, errors);

    return errors;
}

void ScenarioValidator::validateMapAndBase(const Scenario &scenario,
                                           std::vector<std::string> &errors) const
{
    const MapSpec &map = scenario.map;
    if (!std::isfinite(map.width) || map.width <= 0.0)
    {
        errors.push_back("Map width must be a finite positive number.");
    }
    if (!std::isfinite(map.height) || map.height <= 0.0)
    {
        errors.push_back("Map height must be a finite positive number.");
    }
    if (!std::isfinite(map.cellSize) || map.cellSize <= 0.0)
    {
        errors.push_back("Map cellSize must be a finite positive number.");
    }

    const BaseSpec &base = scenario.base;
    if (!isFiniteVec(base.position) || !isInsideMap(base.position, map))
    {
        errors.push_back("Base position must be finite and inside map bounds.");
    }
    if (!std::isfinite(base.commRange) || base.commRange <= 0.0)
    {
        errors.push_back("Base commRange must be a finite positive number.");
    }
}

void ScenarioValidator::validateZones(const std::vector<ZoneSpec> &zones,
                                      const std::string &label,
                                      std::vector<std::string> &errors) const
{
    std::unordered_set<std::string> seenIds;

    for (std::size_t i = 0; i < zones.size(); ++i)
    {
        const ZoneSpec &z = zones[i];
        if (z.id.empty())
        {
            errors.push_back(label + "[" + std::to_string(i) + "] id must not be empty.");
        }
        else if (!seenIds.insert(z.id).second)
        {
            errors.push_back("Duplicate " + label + " id: " + z.id);
        }

        if (!isFiniteVec(z.position))
        {
            errors.push_back(label + " '" + z.id + "' has non-finite position.");
        }

        if (z.shape == ZoneShape::Rectangle)
        {
            if (!std::isfinite(z.width) || z.width <= 0.0 ||
                !std::isfinite(z.height) || z.height <= 0.0)
            {
                errors.push_back(label + " '" + z.id + "' rectangle requires positive width and height.");
            }
        }
        else if (z.shape == ZoneShape::Circle)
        {
            if (!std::isfinite(z.radius) || z.radius <= 0.0)
            {
                errors.push_back(label + " '" + z.id + "' circle requires positive radius.");
            }
        }
    }
}

void ScenarioValidator::validateThreats(const Scenario &scenario,
                                        std::vector<std::string> &errors) const
{
    std::unordered_set<std::string> seenIds;

    for (std::size_t i = 0; i < scenario.radarZones.size(); ++i)
    {
        const ThreatZone &t = scenario.radarZones[i];
        if (t.id.empty())
        {
            errors.push_back("radar_zone[" + std::to_string(i) + "] id must not be empty.");
        }
        else if (!seenIds.insert(t.id).second)
        {
            errors.push_back("Duplicate radar_zone id: " + t.id);
        }

        if (!isFiniteVec(t.center))
        {
            errors.push_back("radar_zone '" + t.id + "' has non-finite center.");
        }
        if (!std::isfinite(t.radius) || t.radius <= 0.0)
        {
            errors.push_back("radar_zone '" + t.id + "' radius must be positive.");
        }
        if (!std::isfinite(t.cost) || t.cost < 0.0)
        {
            errors.push_back("radar_zone '" + t.id + "' cost must be >= 0.");
        }
    }
}

void ScenarioValidator::validateUavs(const Scenario &scenario,
                                     std::vector<std::string> &errors) const
{
    if (scenario.uavs.empty())
    {
        errors.push_back("Scenario must contain at least one UAV.");
        return;
    }

    std::unordered_set<int> seenIds;

    for (std::size_t i = 0; i < scenario.uavs.size(); ++i)
    {
        const UAVSpec &u = scenario.uavs[i];
        const std::string prefix = "UAV id=" + std::to_string(u.id) + ": ";

        if (u.id <= 0)
        {
            errors.push_back("UAV[" + std::to_string(i) + "] id must be positive.");
        }
        else if (!seenIds.insert(u.id).second)
        {
            errors.push_back("Duplicate UAV id: " + std::to_string(u.id));
        }

        if (!std::isfinite(u.maxSpeed) || u.maxSpeed <= 0.0)
        {
            errors.push_back(prefix + "maxSpeed must be positive.");
        }
        if (!std::isfinite(u.batteryPct) || u.batteryPct < 0.0 || u.batteryPct > 100.0)
        {
            errors.push_back(prefix + "batteryPct must be between 0 and 100.");
        }
        if (!std::isfinite(u.commRange) || u.commRange <= 0.0)
        {
            errors.push_back(prefix + "commRange must be positive.");
        }

        if (!isFiniteVec(u.position) || !isInsideMap(u.position, scenario.map))
        {
            errors.push_back(prefix + "start position is outside map bounds.");
        }
        else if (isPointBlocked(u.position, scenario))
        {
            errors.push_back(prefix + "start position is inside an obstacle or no-fly zone.");
        }

        if (!isFiniteVec(u.target) || !isInsideMap(u.target, scenario.map))
        {
            errors.push_back(prefix + "target position is outside map bounds.");
        }
        else if (isPointBlocked(u.target, scenario))
        {
            errors.push_back(prefix + "target position is inside an obstacle or no-fly zone.");
        }
    }
}

bool ScenarioValidator::isInsideMap(const Vec2 &point, const MapSpec &map) const
{
    return point.x >= 0.0 && point.x <= map.width &&
           point.y >= 0.0 && point.y <= map.height;
}

bool ScenarioValidator::isPointInZone(const Vec2 &point, const ZoneSpec &zone) const
{
    if (zone.shape == ZoneShape::Rectangle)
    {
        return point.x >= zone.position.x && point.x <= zone.position.x + zone.width &&
               point.y >= zone.position.y && point.y <= zone.position.y + zone.height;
    }
    return point.distanceTo(zone.position) <= zone.radius;
}

bool ScenarioValidator::isPointBlocked(const Vec2 &point, const Scenario &scenario) const
{
    for (const ZoneSpec &obs : scenario.obstacles)
    {
        if (isPointInZone(point, obs))
        {
            return true;
        }
    }
    for (const ZoneSpec &nfz : scenario.noFlyZones)
    {
        if (isPointInZone(point, nfz))
        {
            return true;
        }
    }
    return false;
}
void ScenarioValidator::validateMissionEvents(const Scenario &scenario,
                                              std::vector<std::string> &errors) const
{
    std::unordered_set<int> validUavIds;
    for (const UAVSpec &u : scenario.uavs)
    {
        if (u.id > 0)
        {
            validUavIds.insert(u.id);
        }
    }

    std::unordered_set<std::string> seenEventIds;
    for (std::size_t i = 0; i < scenario.missionEvents.size(); ++i)
    {
        const MissionEvent &ev = scenario.missionEvents[i];
        const std::string prefix = "mission_events[" + std::to_string(i) + "] ('" + ev.id + "'): ";

        if (ev.id.empty())
        {
            errors.push_back("mission_events[" + std::to_string(i) + "] id must not be empty.");
        }
        else if (!seenEventIds.insert(ev.id).second)
        {
            errors.push_back("Duplicate mission_event id: " + ev.id);
        }

        if (validUavIds.find(ev.when.uavId) == validUavIds.end())
        {
            errors.push_back(prefix + "trigger uavId " + std::to_string(ev.when.uavId) + " does not exist.");
        }

        const double axisLimit = (ev.when.axis == MissionTriggerAxis::X) ? scenario.map.width : scenario.map.height;
        if (!std::isfinite(ev.when.atLeast) || ev.when.atLeast < 0.0 || ev.when.atLeast > axisLimit)
        {
            errors.push_back(prefix + "trigger atLeast must be finite and within map bounds.");
        }

        if (ev.targets.empty())
        {
            errors.push_back(prefix + "targets list must not be empty.");
            continue;
        }

        std::unordered_set<int> seenTargetUavIds;
        for (std::size_t j = 0; j < ev.targets.size(); ++j)
        {
            const MissionTargetUpdate &tu = ev.targets[j];
            if (validUavIds.find(tu.uavId) == validUavIds.end())
            {
                errors.push_back(prefix + "target[" + std::to_string(j) + "] uavId " + std::to_string(tu.uavId) + " does not exist.");
            }
            else if (!seenTargetUavIds.insert(tu.uavId).second)
            {
                errors.push_back(prefix + "duplicate target uavId " + std::to_string(tu.uavId) + ".");
            }

            if (!isFiniteVec(tu.target) || !isInsideMap(tu.target, scenario.map))
            {
                errors.push_back(prefix + "target for UAV " + std::to_string(tu.uavId) + " is outside map bounds.");
            }
            else if (isPointBlocked(tu.target, scenario))
            {
                errors.push_back(prefix + "target for UAV " + std::to_string(tu.uavId) + " is inside an obstacle or no-fly zone.");
            }
        }
    }
}