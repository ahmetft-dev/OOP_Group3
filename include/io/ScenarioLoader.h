#ifndef SCENARIO_LOADER_H
#define SCENARIO_LOADER_H

#include "io/Scenario.h"
#include <optional>
#include <string>
#include <vector>

struct ScenarioLoadResult
{
    std::optional<Scenario> scenario;
    std::vector<std::string> errors;

    bool ok() const
    {
        return scenario.has_value() && errors.empty();
    }
};

class ScenarioLoader
{
public:
    ScenarioLoadResult loadFromFile(const std::string &filePath) const;
    ScenarioLoadResult loadFromString(const std::string &jsonText) const;
};

#endif // SCENARIO_LOADER_H