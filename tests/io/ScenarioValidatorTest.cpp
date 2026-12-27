#include "io/ScenarioValidator.h"

#include <cstdlib>
#include <iostream>
#define REQUIRE_TRUE(expr) do { if (!(expr)) { std::cerr << "CHECK FAILED at " << __FILE__ << ":" << __LINE__ << ": " << #expr << "\n"; std::exit(1); } } while (false)
#include <iostream>

namespace
{

    Scenario makeValidScenario()
    {
        Scenario s;
        s.version = 1;
        s.seed = 42;
        s.map = MapSpec{800.0, 600.0, 20.0};
        s.base = BaseSpec{{50.0, 300.0}, 250.0};
        s.formation = FormationType::V;

        UAVSpec u1;
        u1.id = 1;
        u1.type = UAVType::Recon;
        u1.position = {80.0, 250.0};
        u1.maxSpeed = 30.0;
        u1.batteryPct = 100.0;
        u1.commRange = 200.0;
        u1.target = {700.0, 250.0};

        UAVSpec u2;
        u2.id = 2;
        u2.type = UAVType::Cargo;
        u2.position = {80.0, 350.0};
        u2.maxSpeed = 22.0;
        u2.batteryPct = 85.0;
        u2.commRange = 180.0;
        u2.target = {700.0, 350.0};

        s.uavs.push_back(u1);
        s.uavs.push_back(u2);

        ZoneSpec obs;
        obs.id = "OBS1";
        obs.shape = ZoneShape::Rectangle;
        obs.position = {300.0, 200.0};
        obs.width = 80.0;
        obs.height = 120.0;
        s.obstacles.push_back(obs);

        ThreatZone radar;
        radar.id = "R1";
        radar.center = {500.0, 300.0};
        radar.radius = 75.0;
        radar.cost = 50.0;
        s.radarZones.push_back(radar);

        return s;
    }

} // namespace

int main()
{
    ScenarioValidator validator;

    // Test 1: Gecerli senaryo sifir hata donmeli
    {
        Scenario valid = makeValidScenario();
        auto errors = validator.validate(valid);
        REQUIRE_TRUE(errors.empty());
        std::cout << "[PASS] Valid scenario\n";
    }

    // Test 2: Desteklenmeyen version reddedilmeli
    {
        Scenario badVersion = makeValidScenario();
        badVersion.version = 99;
        auto errors = validator.validate(badVersion);
        REQUIRE_TRUE(!errors.empty());
        std::cout << "[PASS] Unsupported version rejected (" << errors[0] << ")\n";
    }

    // Test 3: Duplicate UAV ID reddedilmeli (D05)
    {
        Scenario dupId = makeValidScenario();
        dupId.uavs[1].id = dupId.uavs[0].id;
        auto errors = validator.validate(dupId);
        REQUIRE_TRUE(!errors.empty());
        std::cout << "[PASS] Duplicate UAV ID rejected (" << errors[0] << ")\n";
    }

    // Test 4: Obstacle icinde baslayan UAV reddedilmeli (D06)
    {
        Scenario blocked = makeValidScenario();
        blocked.uavs[0].position = {320.0, 240.0}; // OBS1 (300..380, 200..320) icinde
        auto errors = validator.validate(blocked);
        REQUIRE_TRUE(!errors.empty());
        std::cout << "[PASS] UAV starting inside obstacle rejected (" << errors[0] << ")\n";
    }

    // Test 5: Negatif radar cost veya sifir radius reddedilmeli (D07)
    {
        Scenario badRadar = makeValidScenario();
        badRadar.radarZones[0].radius = 0.0;
        badRadar.radarZones[0].cost = -10.0;
        auto errors = validator.validate(badRadar);
        REQUIRE_TRUE(errors.size() >= 2);
        std::cout << "[PASS] Invalid radar radius/cost rejected (" << errors.size() << " errors)\n";
    }

    std::cout << "All ScenarioValidator tests passed!\n";
    return 0;
}