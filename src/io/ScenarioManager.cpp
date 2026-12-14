#include "io/ScenarioManager.h"
#include "io/ScenarioLoader.h"

bool ScenarioManager::loadScenario(const std::string &filePath)
{
    ScenarioLoader loader;
    ScenarioLoadResult result = loader.loadFromFile(filePath);
    if (!result.ok())
    {
        lastErrors_ = std::move(result.errors);
        return false;
    }

    activeScenario_ = std::move(result.scenario);
    activeFilePath_ = filePath;
    lastErrors_.clear();
    return true;
}

bool ScenarioManager::loadScenarioFromString(const std::string &jsonText,
                                             const std::string &sourceLabel)
{
    ScenarioLoader loader;
    ScenarioLoadResult result = loader.loadFromString(jsonText);
    if (!result.ok())
    {
        lastErrors_ = std::move(result.errors);
        return false;
    }

    activeScenario_ = std::move(result.scenario);
    activeFilePath_ = sourceLabel;
    lastErrors_.clear();
    return true;
}

bool ScenarioManager::hasActiveScenario() const
{
    return activeScenario_.has_value();
}

const std::optional<Scenario> &ScenarioManager::activeScenario() const
{
    return activeScenario_;
}

const std::string &ScenarioManager::activeFilePath() const
{
    return activeFilePath_;
}

const std::vector<std::string> &ScenarioManager::lastErrors() const
{
    return lastErrors_;
}

void ScenarioManager::clear()
{
    activeScenario_.reset();
    activeFilePath_.clear();
    lastErrors_.clear();
}