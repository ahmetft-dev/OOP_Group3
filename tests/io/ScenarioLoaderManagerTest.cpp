#include "io/ScenarioLoader.h"
#include "io/ScenarioManager.h"

#include <cassert>
#include <iostream>
#include <string>

int main()
{
    ScenarioLoader loader;

    // Test 1: Python ile uretilen 4 resmi senaryo dosyasi sorunsuz yuklenmeli (D02)
    {
        auto rBasic = loader.loadFromFile("data/scenarios/basic.json");
        assert(rBasic.ok());
        assert(rBasic.scenario->uavs.size() == 3);
        assert(rBasic.scenario->formation == FormationType::None);
        assert(rBasic.scenario->seed.has_value() && *rBasic.scenario->seed == 101);

        auto rObs = loader.loadFromFile("data/scenarios/obstacle_test.json");
        assert(rObs.ok());
        assert(rObs.scenario->uavs.size() == 4);
        assert(rObs.scenario->obstacles.size() == 6);
        assert(rObs.scenario->noFlyZones.size() == 2);

        auto rSwarm = loader.loadFromFile("data/scenarios/swarm_test.json");
        assert(rSwarm.ok());
        assert(rSwarm.scenario->uavs.size() == 8);
        assert(rSwarm.scenario->formation == FormationType::V);

        auto rDemo = loader.loadFromFile("data/scenarios/demo.json");
        assert(rDemo.ok());
        assert(rDemo.scenario->uavs.size() == 6);
        assert(rDemo.scenario->formation == FormationType::Circle);

        std::cout << "[PASS] All 4 generated JSON scenario files loaded & validated\n";
    }

    // Test 2: Bozuk JSON reddedilmeli (D03)
    {
        auto res = loader.loadFromString("{ \"version\": 1, broken");
        assert(!res.ok());
        assert(!res.scenario.has_value());
        assert(!res.errors.empty());
        std::cout << "[PASS] Malformed JSON rejected (" << res.errors[0] << ")\n";
    }

    // Test 3: Zorunlu alanlari eksik JSON reddedilmeli (D04)
    {
        auto res = loader.loadFromString(R"({ "version": 1 })");
        assert(!res.ok());
        assert(res.errors.size() >= 3); // map, base, uavs eksik
        std::cout << "[PASS] Missing required fields rejected (" << res.errors.size() << " errors)\n";
    }

    // Test 4: Olmayan dosya guvenli sekilde reddedilmeli
    {
        auto res = loader.loadFromFile("data/scenarios/non_existent_file.json");
        assert(!res.ok());
        assert(!res.errors.empty());
        std::cout << "[PASS] Missing file rejected safely\n";
    }

    // Test 5: ScenarioManager hatali yuklemede mevcut aktif senaryoyu bozmamali
    {
        ScenarioManager manager;
        assert(!manager.hasActiveScenario());

        assert(manager.loadScenario("data/scenarios/basic.json"));
        assert(manager.hasActiveScenario());
        assert(manager.activeScenario()->uavs.size() == 3);
        assert(manager.activeFilePath() == "data/scenarios/basic.json");
        assert(manager.lastErrors().empty());

        // Bozuk senaryo denersek false donmeli ama basic.json korunmali
        assert(!manager.loadScenarioFromString("{ invalid json", "broken.json"));
        assert(!manager.lastErrors().empty());
        assert(manager.hasActiveScenario());
        assert(manager.activeScenario()->uavs.size() == 3);
        assert(manager.activeFilePath() == "data/scenarios/basic.json");

        // Yeni gecerli senaryoya gecis temiz olmali
        assert(manager.loadScenario("data/scenarios/swarm_test.json"));
        assert(manager.activeScenario()->uavs.size() == 8);
        assert(manager.lastErrors().empty());

        manager.clear();
        assert(!manager.hasActiveScenario());
        std::cout << "[PASS] ScenarioManager preserves active state on failed load\n";
    }

    std::cout << "All ScenarioLoader & ScenarioManager tests passed!\n";
    return 0;
}