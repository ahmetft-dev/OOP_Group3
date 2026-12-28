#include "io/ScenarioLoader.h"
#include "io/ScenarioManager.h"

#include <cstdlib>
#include <iostream>
#define REQUIRE_TRUE(expr) do { if (!(expr)) { std::cerr << "CHECK FAILED at " << __FILE__ << ":" << __LINE__ << ": " << #expr << "\n"; std::exit(1); } } while (false)
#include <iostream>
#include <filesystem>
#include <fstream>
#include <string>

int main()
{
    ScenarioLoader loader;

    // Test 1: Python ile uretilen 4 resmi senaryo dosyasi sorunsuz yuklenmeli (D02)
    {
        auto rBasic = loader.loadFromFile("data/scenarios/basic.json");
        REQUIRE_TRUE(rBasic.ok());
        REQUIRE_TRUE(rBasic.scenario->uavs.size() == 3);
        REQUIRE_TRUE(rBasic.scenario->formation == FormationType::None);
        REQUIRE_TRUE(rBasic.scenario->seed.has_value() && *rBasic.scenario->seed == 101);

        auto rObs = loader.loadFromFile("data/scenarios/obstacle_test.json");
        REQUIRE_TRUE(rObs.ok());
        REQUIRE_TRUE(rObs.scenario->uavs.size() == 4);
        REQUIRE_TRUE(rObs.scenario->obstacles.size() == 6);
        REQUIRE_TRUE(rObs.scenario->noFlyZones.size() == 2);

        auto rSwarm = loader.loadFromFile("data/scenarios/swarm_test.json");
        REQUIRE_TRUE(rSwarm.ok());
        REQUIRE_TRUE(rSwarm.scenario->uavs.size() == 8);
        REQUIRE_TRUE(rSwarm.scenario->formation == FormationType::V);

        auto rDemo = loader.loadFromFile("data/scenarios/demo.json");
        REQUIRE_TRUE(rDemo.ok());
        REQUIRE_TRUE(rDemo.scenario->uavs.size() == 6);
        REQUIRE_TRUE(rDemo.scenario->formation == FormationType::Circle);

        std::cout << "[PASS] All 4 generated JSON scenario files loaded & validated\n";
    }

    // Test 2: Bozuk JSON reddedilmeli (D03)
    {
        auto res = loader.loadFromString("{ \"version\": 1, broken");
        REQUIRE_TRUE(!res.ok());
        REQUIRE_TRUE(!res.scenario.has_value());
        REQUIRE_TRUE(!res.errors.empty());
        std::cout << "[PASS] Malformed JSON rejected (" << res.errors[0] << ")\n";
    }

    // Test 3: Zorunlu alanlari eksik JSON reddedilmeli (D04)
    {
        auto res = loader.loadFromString(R"({ "version": 1 })");
        REQUIRE_TRUE(!res.ok());
        REQUIRE_TRUE(res.errors.size() >= 3); // map, base, uavs eksik
        std::cout << "[PASS] Missing required fields rejected (" << res.errors.size() << " errors)\n";
    }

    // Test 4: Olmayan dosya guvenli sekilde reddedilmeli
    {
        auto res = loader.loadFromFile("data/scenarios/non_existent_file.json");
        REQUIRE_TRUE(!res.ok());
        REQUIRE_TRUE(!res.errors.empty());
        std::cout << "[PASS] Missing file rejected safely\n";
    }

    // Test 5: ScenarioManager hatali yuklemede mevcut aktif senaryoyu bozmamali
    {
        ScenarioManager manager;
        REQUIRE_TRUE(!manager.hasActiveScenario());

        REQUIRE_TRUE(manager.loadScenario("data/scenarios/basic.json"));
        REQUIRE_TRUE(manager.hasActiveScenario());
        REQUIRE_TRUE(manager.activeScenario()->uavs.size() == 3);
        REQUIRE_TRUE(manager.activeFilePath() == "data/scenarios/basic.json");
        REQUIRE_TRUE(manager.lastErrors().empty());

        // Bozuk senaryo denersek false donmeli ama basic.json korunmali
        REQUIRE_TRUE(!manager.loadScenarioFromString("{ invalid json", "broken.json"));
        REQUIRE_TRUE(!manager.lastErrors().empty());
        REQUIRE_TRUE(manager.hasActiveScenario());
        REQUIRE_TRUE(manager.activeScenario()->uavs.size() == 3);
        REQUIRE_TRUE(manager.activeFilePath() == "data/scenarios/basic.json");

        // Yeni gecerli senaryoya gecis temiz olmali
        REQUIRE_TRUE(manager.loadScenario("data/scenarios/swarm_test.json"));
        REQUIRE_TRUE(manager.activeScenario()->uavs.size() == 8);
        REQUIRE_TRUE(manager.lastErrors().empty());

        manager.clear();
        REQUIRE_TRUE(!manager.hasActiveScenario());
        std::cout << "[PASS] ScenarioManager preserves active state on failed load\n";
    }

    // Test 6: Yeni taktik senaryolar sorunsuz yuklenmeli ve dogrulanmali
    {
        auto rEscort = loader.loadFromFile("data/scenarios/formation_escort.json");
        REQUIRE_TRUE(rEscort.ok());
        REQUIRE_TRUE(rEscort.scenario->uavs.size() == 5);
        REQUIRE_TRUE(rEscort.scenario->formation == FormationType::V);
        REQUIRE_TRUE(rEscort.scenario->obstacles.size() == 3);
        REQUIRE_TRUE(rEscort.scenario->radarZones.size() == 1);
        REQUIRE_TRUE(rEscort.scenario->noFlyZones.size() == 1);

        auto rPatrol = loader.loadFromFile("data/scenarios/circle_patrol_relay.json");
        REQUIRE_TRUE(rPatrol.ok());
        REQUIRE_TRUE(rPatrol.scenario->uavs.size() == 6);
        REQUIRE_TRUE(rPatrol.scenario->formation == FormationType::Circle);
        REQUIRE_TRUE(rPatrol.scenario->uavs[0].patrolWaypoints.size() == 3);
        REQUIRE_TRUE(rPatrol.scenario->uavs[4].payloadWeightKg == 5.0);
        REQUIRE_TRUE(rPatrol.scenario->noFlyZones.size() == 2);

        auto rRtl = loader.loadFromFile("data/scenarios/low_battery_rtl.json");
        REQUIRE_TRUE(rRtl.ok());
        REQUIRE_TRUE(rRtl.scenario->uavs.size() == 5);
        REQUIRE_TRUE(rRtl.scenario->formation == FormationType::None);
        REQUIRE_TRUE(rRtl.scenario->uavs[0].batteryPct == 22.0);
        REQUIRE_TRUE(rRtl.scenario->radarZones.size() == 1);

        std::cout << "[PASS] All 3 new tactical JSON scenarios loaded & validated\n";
    }

    // Test 7 (D3): 5-UAV mission_events senaryolari ve gecersiz olay reddi
    {
        auto rCircle = loader.loadFromFile("data/scenarios/demo_circle_5uav_turn.json");
        REQUIRE_TRUE(rCircle.ok());
        REQUIRE_TRUE(rCircle.scenario->uavs.size() == 5);
        REQUIRE_TRUE(rCircle.scenario->formation == FormationType::Circle);
        REQUIRE_TRUE(rCircle.scenario->missionEvents.size() == 2);
        REQUIRE_TRUE(rCircle.scenario->missionEvents[0].id == "turn");
        REQUIRE_TRUE(rCircle.scenario->missionEvents[0].when.axis == MissionTriggerAxis::X);
        REQUIRE_TRUE(rCircle.scenario->missionEvents[0].targets.size() == 5);
        REQUIRE_TRUE(rCircle.scenario->missionEvents[1].id == "split");
        REQUIRE_TRUE(rCircle.scenario->missionEvents[1].when.axis == MissionTriggerAxis::Y);

        auto rV = loader.loadFromFile("data/scenarios/demo_v_5uav_turn.json");
        REQUIRE_TRUE(rV.ok());
        REQUIRE_TRUE(rV.scenario->formation == FormationType::V);
        REQUIRE_TRUE(rV.scenario->missionEvents.size() == 2);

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
        REQUIRE_TRUE(!badEv.ok());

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
        REQUIRE_TRUE(!dupEv.ok());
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
        REQUIRE_TRUE(okBase.ok() && okBase.scenario->missionEvents.size() == 1);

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
            REQUIRE_TRUE(!r.ok() && !r.errors.empty());
        }
    }
    // Test 9 (D1+D2): 7 Core-breaking mutations, JSON syntax/Unicode parity, ScenarioManager preservation
    {
        ScenarioManager mgr;
        const bool okDemo = mgr.loadScenario("data/scenarios/demo.json");
        REQUIRE_TRUE(okDemo);
        REQUIRE_TRUE(mgr.hasActiveScenario());
        const std::size_t origUavCount = mgr.activeScenario()->uavs.size();

        auto mk = [](const std::string &extraUavFields, const std::string &extraRoot = "") {
            return std::string(R"({"version":1,"map":{"width":500,"height":500,"cell_size":10},)"
                               R"("base":{"position":{"x":50,"y":50},"comm_range":500},)"
                               R"("uavs":[{"id":1,"type":"Recon","position":{"x":60,"y":60},"target":{"x":200,"y":60},"max_speed":15,"battery_pct":100,"comm_range":250)")
                   + extraUavFields + "}]" + extraRoot + "}";
        };

        // D1: 7 invalid cases must fail
        REQUIRE_TRUE(!loader.loadFromString(mk(R"(,"max_acceleration":-1)")).ok());
        REQUIRE_TRUE(!loader.loadFromString(mk(R"(,"max_turn_rate_rad_per_sec":0)")).ok());
        REQUIRE_TRUE(!loader.loadFromString(mk(R"(,"sensor_duty":1.5)")).ok());
        REQUIRE_TRUE(!loader.loadFromString(mk(R"(,"payload_weight_kg":-1)")).ok());
        REQUIRE_TRUE(!loader.loadFromString(mk(R"(,"patrol_waypoints":[{"x":-1,"y":0}])")).ok());
        REQUIRE_TRUE(!loader.loadFromString(
            R"({"version":1,"map":{"width":500,"height":500,"cell_size":10},"base":{"position":{"x":50,"y":50},"comm_range":500},"uavs":[{"id":1,"type":"Recon","position":{"x":500,"y":60},"target":{"x":200,"y":60},"max_speed":15,"battery_pct":100,"comm_range":250}]})").ok());
        REQUIRE_TRUE(!loader.loadFromString(mk("",
            R"(,"obstacles":[{"id":"z1","shape":"Circle","position":{"x":300,"y":300},"radius":20}],"radar_zones":[{"id":"z1","center":{"x":400,"y":400},"radius":20,"cost":2.0}])")).ok());

        // D2: Unicode \u015f == UTF-8 s-cedilla, reject leading zero 01, raw newline, int32 overflow
        auto uEsc = loader.loadFromString(mk("", R"(,"radar_zones":[{"id":"radar_\u015f","center":{"x":350,"y":350},"radius":20,"cost":0.0}])"));
        REQUIRE_TRUE(uEsc.ok());
        REQUIRE_TRUE(uEsc.scenario->radarZones[0].id == "radar_\xC5\x9F");
        REQUIRE_TRUE(!loader.loadFromString(R"({"version":01,"map":{"width":500,"height":500,"cell_size":10},"base":{"position":{"x":50,"y":50},"comm_range":500},"uavs":[]})").ok());
        REQUIRE_TRUE(!loader.loadFromString(mk("", ",\"radar_zones\":[{\"id\":\"rad\nar\",\"center\":{\"x\":350,\"y\":350},\"radius\":20,\"cost\":1}]")).ok());
        REQUIRE_TRUE(!loader.loadFromString(
            R"({"version":1,"map":{"width":500,"height":500,"cell_size":10},"base":{"position":{"x":50,"y":50},"comm_range":500},"uavs":[{"id":4294967296,"type":"Recon","position":{"x":60,"y":60},"target":{"x":200,"y":60},"max_speed":15,"battery_pct":100,"comm_range":250}]})").ok());

        // ScenarioManager must preserve previous valid scenario after failed load
        const bool badLoad = mgr.loadScenarioFromString(mk(R"(,"max_acceleration":-1)"));
        REQUIRE_TRUE(!badLoad && !mgr.lastErrors().empty());
        REQUIRE_TRUE(mgr.hasActiveScenario() && mgr.activeScenario()->uavs.size() == origUavCount);
    }
    // Test 10 (JSON Parity 4 Cases + Valid UTF-8/Emoji via loadFromString & loadFromFile)
    {
        ScenarioManager mgr;
        REQUIRE_TRUE(mgr.loadScenario("data/scenarios/demo.json"));
        const std::size_t origCount = mgr.activeScenario()->uavs.size();

        const auto tmpDir = std::filesystem::temp_directory_path() / "aerogrid_io_parity_test";
        std::error_code ec;
        std::filesystem::remove_all(tmpDir, ec);
        std::filesystem::create_directories(tmpDir, ec);

        auto mkCase = [](const std::string &uavSpeed, const std::string &extra) {
            return std::string(R"({"version":1,"map":{"width":500,"height":500,"cell_size":10},"base":{"position":{"x":50,"y":50},"comm_range":500},"uavs":[{"id":1,"type":"Recon","position":{"x":60,"y":60},"target":{"x":200,"y":60},"max_speed":)")
                + uavSpeed + R"(,"battery_pct":100,"comm_range":250}])" + extra + "}";
        };

        auto checkBoth = [&](const std::string &name, const std::string &payload, bool expectOk) {
            const auto strRes = loader.loadFromString(payload);
            REQUIRE_TRUE(strRes.ok() == expectOk);
            const auto filePath = tmpDir / (name + ".json");
            {
                std::ofstream out(filePath, std::ios::binary);
                out.write(payload.data(), static_cast<std::streamsize>(payload.size()));
            }
            const auto fileRes = loader.loadFromFile(filePath.string());
            REQUIRE_TRUE(fileRes.ok() == expectOk);
            if (!expectOk) {
                REQUIRE_TRUE(!strRes.errors.empty() && !fileRes.errors.empty());
                REQUIRE_TRUE(!mgr.loadScenario(filePath.string()));
                REQUIRE_TRUE(mgr.hasActiveScenario() && mgr.activeScenario()->uavs.size() == origCount);
            }
            return fileRes;
        };

        checkBoth("bad_radius_obs", mkCase("15", R"(,"obstacles":[{"id":"o1","shape":"Rectangle","position":{"x":200,"y":200},"width":40,"height":30,"radius":"wrong"}])"), false);
        checkBoth("bad_radius_nfz", mkCase("15", R"(,"no_fly_zones":[{"id":"n1","shape":"Rectangle","position":{"x":200,"y":200},"width":40,"height":30,"radius":"wrong"}])"), false);
        checkBoth("valid_zero_radius", mkCase("15", R"(,"obstacles":[{"id":"o1","shape":"Rectangle","position":{"x":200,"y":200},"width":40,"height":30,"radius":0.0}])"), true);
        checkBoth("huge_num", mkCase("1" + std::string(400, '0'), ""), false);
        checkBoth("bad_surrogate", mkCase("15", R"(,"radar_zones":[{"id":"radar_\uD800","center":{"x":300,"y":300},"radius":20,"cost":1.0}])"), false);
        checkBoth("invalid_utf8_ff", mkCase("15", std::string(R"(,"radar_zones":[{"id":"radar_)") + std::string(1, '\xFF') + R"(","center":{"x":300,"y":300},"radius":20,"cost":1.0}])"), false);
        checkBoth("invalid_utf8_overlong", mkCase("15", std::string(R"(,"radar_zones":[{"id":"radar_)") + "\xC0\xAF" + R"(","center":{"x":300,"y":300},"radius":20,"cost":1.0}])"), false);
        checkBoth("invalid_utf8_surr", mkCase("15", std::string(R"(,"radar_zones":[{"id":"radar_)") + "\xED\xA0\x80" + R"(","center":{"x":300,"y":300},"radius":20,"cost":1.0}])"), false);

        const auto validRes = checkBoth("valid_utf8_emoji", mkCase("15", R"(,"radar_zones":[{"id":"radar_\u015f\uD83D\uDE80","center":{"x":300,"y":300},"radius":20,"cost":1.0}])"), true);
        REQUIRE_TRUE(validRes.scenario->radarZones[0].id == "radar_\xC5\x9F\xF0\x9F\x9A\x80");

        std::filesystem::remove_all(tmpDir, ec);
    }
    std::cout << "All ScenarioLoader & ScenarioManager tests passed!\n";
    return 0;
}
