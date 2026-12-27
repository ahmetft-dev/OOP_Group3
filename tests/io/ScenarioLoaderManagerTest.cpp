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

    // Test 6: Yeni taktik senaryolar sorunsuz yuklenmeli ve dogrulanmali
    {
        auto rEscort = loader.loadFromFile("data/scenarios/formation_escort.json");
        assert(rEscort.ok());
        assert(rEscort.scenario->uavs.size() == 5);
        assert(rEscort.scenario->formation == FormationType::V);
        assert(rEscort.scenario->obstacles.size() == 3);
        assert(rEscort.scenario->radarZones.size() == 1);
        assert(rEscort.scenario->noFlyZones.size() == 1);

        auto rPatrol = loader.loadFromFile("data/scenarios/circle_patrol_relay.json");
        assert(rPatrol.ok());
        assert(rPatrol.scenario->uavs.size() == 6);
        assert(rPatrol.scenario->formation == FormationType::Circle);
        assert(rPatrol.scenario->uavs[0].patrolWaypoints.size() == 3);
        assert(rPatrol.scenario->uavs[4].payloadWeightKg == 5.0);
        assert(rPatrol.scenario->noFlyZones.size() == 2);

        auto rRtl = loader.loadFromFile("data/scenarios/low_battery_rtl.json");
        assert(rRtl.ok());
        assert(rRtl.scenario->uavs.size() == 5);
        assert(rRtl.scenario->formation == FormationType::None);
        assert(rRtl.scenario->uavs[0].batteryPct == 22.0);
        assert(rRtl.scenario->radarZones.size() == 1);

        std::cout << "[PASS] All 3 new tactical JSON scenarios loaded & validated\n";
    }

    // Test 7 (D3): 5-UAV mission_events senaryolari ve gecersiz olay reddi
    {
        auto rCircle = loader.loadFromFile("data/scenarios/demo_circle_5uav_turn.json");
        assert(rCircle.ok());
        assert(rCircle.scenario->uavs.size() == 5);
        assert(rCircle.scenario->formation == FormationType::Circle);
        assert(rCircle.scenario->missionEvents.size() == 2);
        assert(rCircle.scenario->missionEvents[0].id == "turn");
        assert(rCircle.scenario->missionEvents[0].when.axis == MissionTriggerAxis::X);
        assert(rCircle.scenario->missionEvents[0].targets.size() == 5);
        assert(rCircle.scenario->missionEvents[1].id == "split");
        assert(rCircle.scenario->missionEvents[1].when.axis == MissionTriggerAxis::Y);

        auto rV = loader.loadFromFile("data/scenarios/demo_v_5uav_turn.json");
        assert(rV.ok());
        assert(rV.scenario->formation == FormationType::V);
        assert(rV.scenario->missionEvents.size() == 2);

        auto badEv = loader.loadFromString(R"({
            "version": 1,
            "map": {"width": 500, "height": 500, "cell_size": 10},
            "base": {"position": {"x": 50, "y": 50}, "comm_range": 500},
            "uavs": [{"id": 1, "type": "Recon", "position": {"x": 60, "y": 60}, "max_speed": 20, "battery_pct": 100, "comm_range": 500, "target": {"x": 200, "y": 200}}],
            "obstacles": [{"id": "o1", "shape": "Circle", "position": {"x": 300, "y": 300}, "width": 0, "height": 0, "radius": 30}],
            "mission_events": [
                {"id": "e1", "when": {"uavId": 99, "axis": "z", "atLeast": 100}, "targets": [{"id": 1, "x": 300, "y": 300}]}
            ]
        })");
        assert(!badEv.ok());

        auto dupEv = loader.loadFromString(R"({
            "version": 1,
            "map": {"width": 500, "height": 500, "cell_size": 10},
            "base": {"position": {"x": 50, "y": 50}, "comm_range": 500},
            "uavs": [{"id": 1, "type": "Recon", "position": {"x": 60, "y": 60}, "max_speed": 20, "battery_pct": 100, "comm_range": 500, "target": {"x": 200, "y": 200}}],
            "radar_zones": [{"id": "r1", "center": {"x": 300, "y": 300}, "radius": 40, "cost": 5}],
            "mission_events": [
                {"id": "dup", "when": {"uavId": 1, "axis": "x", "atLeast": 100}, "targets": [{"id": 1, "x": 300, "y": 300}]},
                {"id": "dup", "when": {"uavId": 1, "axis": "y", "atLeast": 120}, "targets": [{"id": 1, "x": 350, "y": 350}]}
            ]
        })");
        assert(!dupEv.ok());
        std::cout << "[PASS] 5-UAV mission_events scenarios and validation rules verified\n";
    }

    // Test 8 (D4): 10 single-fault negative mission_events cases (C++ / Python parity)
    {
        auto makeScenarioJson = [](const std::string &eventsJson) {
            return std::string(R"({
                "version": 1,
                "map": {"width": 500, "height": 500, "cell_size": 10},
                "base": {"position": {"x": 50, "y": 50}, "comm_range": 500},
                "uavs": [{"id": 1, "type": "Recon", "position": {"x": 60, "y": 60}, "target": {"x": 200, "y": 60}, "max_speed": 15, "battery_pct": 100, "comm_range": 250}],
                "mission_events": )") + eventsJson + "}";
        };

        auto okBase = loader.loadFromString(makeScenarioJson(
            R"([{"id":"ev1","when":{"uavId":1,"axis":"x","atLeast":120},"targets":[{"id":1,"x":250,"y":250}]}])"));
        assert(okBase.ok() && okBase.scenario->missionEvents.size() == 1);

        const std::vector<std::string> badCases = {
            R"([{"id":"ev1","when":{"uavId":1,"axis":"z","atLeast":120},"targets":[{"id":1,"x":250,"y":250}]}])",
            R"([{"id":"ev1","when":{"uavId":99,"axis":"x","atLeast":120},"targets":[{"id":1,"x":250,"y":250}]}])",
            R"([{"id":"ev1","when":{"uavId":1,"axis":"x","atLeast":120},"targets":[{"id":99,"x":250,"y":250}]}])",
            R"([{"id":"ev1","when":{"uavId":1,"axis":"x","atLeast":120},"targets":[{"id":1,"x":999,"y":250}]}])",
            R"([{"id":"ev1","when":{"uavId":1,"axis":"x","atLeast":-5},"targets":[{"id":1,"x":250,"y":250}]}])",
            R"([{"id":"ev1","when":{"uavId":1,"axis":"x","atLeast":"100"},"targets":[{"id":1,"x":250,"y":250}]}])",
            R"([{"id":"ev1","when":{"uavId":1,"axis":"x","atLeast":120},"targets":[{"id":1,"x":250,"y":250}]},{"id":"ev1","when":{"uavId":1,"axis":"y","atLeast":150},"targets":[{"id":1,"x":300,"y":300}]}])",
            R"([{"id":"ev1","when":{"uavId":1,"axis":"x","atLeast":120},"targets":[{"id":1,"x":250,"y":250},{"id":1,"x":300,"y":300}]}])",
            R"([{"id":"","when":{"uavId":1,"axis":"x","atLeast":120},"targets":[{"id":1,"x":250,"y":250}]}])",
            R"([{"id":"ev1","when":{"uavId":1,"axis":"x","atLeast":120},"targets":[]}])"
        };

        for (const auto &badEv : badCases) {
            auto r = loader.loadFromString(makeScenarioJson(badEv));
            assert(!r.ok() && !r.errors.empty());
        }
    }
    std::cout << "All ScenarioLoader & ScenarioManager tests passed!\n";
    return 0;
}
