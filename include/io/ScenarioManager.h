#ifndef SCENARIO_MANAGER_H
#define SCENARIO_MANAGER_H

#include "io/Scenario.h"
#include <optional>
#include <string>
#include <vector>

class ScenarioManager
{
public:
    bool loadScenario(const std::string &filePath);
    bool loadScenarioFromString(const std::string &jsonText,
                                const std::string &sourceLabel = "<memory>");

    bool hasActiveScenario() const;
    const std::optional<Scenario> &activeScenario() const;
    const std::string &activeFilePath() const;
    const std::vector<std::string> &lastErrors() const;

    void clear();

private:
    std::optional<Scenario> activeScenario_;
    std::string activeFilePath_;
    std::vector<std::string> lastErrors_;
};

#endif // SCENARIO_MANAGER_H