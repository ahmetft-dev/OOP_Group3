#include "telemetry/TelemetryRecorder.h"

#include <cstdlib>
#include <iostream>
#define REQUIRE_TRUE(expr) do { if (!(expr)) { std::cerr << "CHECK FAILED at " << __FILE__ << ":" << __LINE__ << ": " << #expr << "\n"; std::exit(1); } } while (false)
#include <cmath>
#include <iostream>

namespace {
WorldSnapshot makeSnapshot(double t, int mapRev, double battery, FormationType form) {
    WorldSnapshot snap;
    snap.simTimeSec = t;
    snap.mapRevision = mapRev;
    snap.formation = form;

    UAVSnapshot uav;
    uav.id = 1;
    uav.type = UAVType::Recon;
    uav.position = {10.0 + t, 20.0};
    uav.speed = 25.0;
    uav.batteryPct = battery;
    uav.flightMode = FlightMode::FollowingRoute;
    uav.commStatus = CommStatus::Connected;
    snap.uavs.push_back(uav);
    return snap;
}
} // namespace

int main() {
    // Test 1: Kayit kapaliyken recordIfDue yoksaymali
    {
        TelemetryRecorder rec(0.25, 100);
        REQUIRE_TRUE(!rec.isRecording());
        REQUIRE_TRUE(!rec.recordIfDue(makeSnapshot(0.0, 0, 100.0, FormationType::None)));
        REQUIRE_TRUE(rec.frameCount() == 0);
        REQUIRE_TRUE(!rec.latestFrame().has_value());
    }

    // Test 2: 0.25 sn ornekleme, ayni zamana cift ornek engeli ve sinir kontrolu
    {
        TelemetryRecorder rec(0.25, 100);
        rec.startRecording();
        REQUIRE_TRUE(rec.recordIfDue(makeSnapshot(0.0, 0, 100.0, FormationType::None)));
        REQUIRE_TRUE(!rec.recordIfDue(makeSnapshot(0.0, 0, 99.9, FormationType::None)));
        REQUIRE_TRUE(!rec.recordIfDue(makeSnapshot(0.10, 0, 99.5, FormationType::None)));
        REQUIRE_TRUE(rec.recordIfDue(makeSnapshot(0.25, 0, 99.0, FormationType::None)));
        REQUIRE_TRUE(rec.frameCount() == 2);
        REQUIRE_TRUE(!rec.frameAt(2).has_value());
        REQUIRE_TRUE(std::abs(rec.latestFrame()->timestampSec - 0.25) < 1e-9);
    }

    // Test 3: Kapasite dolunca yalnizca en eski kare atilmali (D13)
    {
        TelemetryRecorder rec(0.25, 3);
        rec.startRecording();
        for (int i = 0; i < 5; ++i) {
            REQUIRE_TRUE(rec.recordIfDue(makeSnapshot(i * 0.25, i, 100.0 - i, FormationType::None)));
        }
        REQUIRE_TRUE(rec.frameCount() == 3);
        REQUIRE_TRUE(std::abs(rec.frameAt(0)->timestampSec - 0.50) < 1e-9);
        REQUIRE_TRUE(std::abs(rec.frameAt(2)->timestampSec - 1.00) < 1e-9);
    }

    // Test 4 (D1): 41 sn -> Pause -> Resume -> 43 sn sirasinda t=0 gecmisi korunmali
    {
        TelemetryRecorder rec(0.25, 3600);
        rec.startRecording();
        for (int step = 0; step <= 820; ++step) { // 0.00 -> 41.00 s (dt = 0.05)
            rec.recordIfDue(makeSnapshot(step * 0.05, 0, 100.0 - step * 0.02, FormationType::Circle));
        }
        const std::size_t countAt41 = rec.frameCount();
        REQUIRE_TRUE(countAt41 == 165); // 0.00, 0.25, ..., 41.00
        (void)countAt41;
        REQUIRE_TRUE(std::abs(rec.frameAt(0)->timestampSec - 0.0) < 1e-9);

        rec.stopRecording(); // Pause
        REQUIRE_TRUE(!rec.recordIfDue(makeSnapshot(41.25, 0, 80.0, FormationType::V)));

        rec.resumeRecording(); // Start (gecmisi silmez)
        rec.resumeRecording(); // Tekrarli cagri zararsiz
        for (int step = 821; step <= 860; ++step) { // 41.05 -> 43.00 s
            rec.recordIfDue(makeSnapshot(step * 0.05, 1, 100.0 - step * 0.02, FormationType::V));
        }

        REQUIRE_TRUE(rec.frameCount() > countAt41);
        REQUIRE_TRUE(std::abs(rec.frameAt(0)->timestampSec - 0.0) < 1e-9);
        REQUIRE_TRUE(std::abs(rec.latestFrame()->timestampSec - 43.0) < 1e-6);
        REQUIRE_TRUE(rec.frameAt(0)->selectedFormation == FormationType::Circle);
        REQUIRE_TRUE(rec.latestFrame()->selectedFormation == FormationType::V);
    }

    // Test 5 (D2): Engeller ve formasyon baglami degere gore kopyalanmali, canli dunya degisince eski kare bozulmamali
    {
        TelemetryRecorder rec(0.25, 100);
        rec.startRecording();

        WorldSnapshot world = makeSnapshot(0.0, 1, 95.0, FormationType::Circle);
        ZoneSpec obs1;
        obs1.id = "obs_1";
        obs1.shape = ZoneShape::Circle;
        obs1.position = {300.0, 300.0};
        obs1.radius = 40.0;
        world.obstacles.push_back(obs1);

        RecordedFormationContext ctx;
        ctx.selectedFormation = FormationType::Circle;
        ctx.appliedFormation = FormationType::Circle;
        ctx.activeMemberIds = {1, 2, 3, 4, 5};
        ctx.reason = "Active 5-UAV circle";

        REQUIRE_TRUE(rec.recordIfDue(world, ctx));

        // Canli dunyayi degistir ve ikinci kareyi kaydet
        world.simTimeSec = 1.0;
        world.mapRevision = 2;
        world.formation = FormationType::V;
        world.uavs[0].batteryPct = 50.0;
        ZoneSpec obs2 = obs1;
        obs2.id = "obs_2";
        world.obstacles.push_back(obs2);
        REQUIRE_TRUE(rec.recordIfDue(world)); // Tek parametreli eski cagri uyumlulugu

        auto f0 = rec.frameAt(0);
        auto f1 = rec.frameAt(1);
        REQUIRE_TRUE(f0.has_value() && f1.has_value());
        REQUIRE_TRUE(f0->obstacles.size() == 1 && f0->obstacles[0].id == "obs_1");
        REQUIRE_TRUE(f0->formation.hasContext);
        REQUIRE_TRUE(f0->formation.appliedFormation == FormationType::Circle);
        REQUIRE_TRUE(f0->formation.activeMemberIds.size() == 5);
        REQUIRE_TRUE(std::abs(f0->uavs[0].batteryPct - 95.0) < 1e-9);

        REQUIRE_TRUE(f1->obstacles.size() == 2);
        REQUIRE_TRUE(!f1->formation.hasContext);
        REQUIRE_TRUE(f1->selectedFormation == FormationType::V);
        REQUIRE_TRUE(rec.framesUpTo(0).size() == 1);
        REQUIRE_TRUE(rec.framesUpTo(1).size() == 2);
    }

    // Test 6 (D1): 4-frame formation sequence (Circle, V, nullopt, None+reason) and full immutability
    {
        TelemetryRecorder rec(0.5, 100);
        rec.startRecording();

        WorldSnapshot world = makeSnapshot(0.0, 1, 98.0, FormationType::Circle);
        world.uavs[0].speed = 12.5;
        world.uavs[0].altitude = 45.0;
        world.threats.push_back(ThreatZone{});
        ZoneSpec nfz;
        nfz.id = "nfz_1";
        world.noFlyZones.push_back(nfz);
        ZoneSpec obs;
        obs.id = "obs_1";
        world.obstacles.push_back(obs);

        RecordedFormationContext ctx;
        ctx.selectedFormation = FormationType::Circle;
        ctx.appliedFormation = FormationType::Circle;
        ctx.activeMemberIds = {1, 2, 3, 4, 5};
        ctx.reason = "Active Circle";
        ctx.hasContext = true;
        REQUIRE_TRUE(rec.recordIfDue(world, ctx));

        world.simTimeSec = 1.0;
        world.mapRevision = 2;
        world.formation = FormationType::V;
        world.uavs[0].batteryPct = 88.0;
        ctx.selectedFormation = FormationType::V;
        ctx.appliedFormation = FormationType::V;
        ctx.activeMemberIds = {1, 2, 3};
        ctx.reason = "Switched to V";
        REQUIRE_TRUE(rec.recordIfDue(world, ctx));

        world.simTimeSec = 2.0;
        world.mapRevision = 3;
        world.formation = FormationType::None;
        REQUIRE_TRUE(rec.recordIfDue(world, std::nullopt));

        world.simTimeSec = 3.0;
        world.mapRevision = 4;
        world.formation = FormationType::Circle;
        RecordedFormationContext noneCtx;
        noneCtx.selectedFormation = FormationType::Circle;
        noneCtx.appliedFormation = FormationType::None;
        noneCtx.reason = "Insufficient healthy UAVs";
        noneCtx.hasContext = true;
        REQUIRE_TRUE(rec.recordIfDue(world, noneCtx));

        // Mutate live world and context objects after recording
        world.uavs.clear();
        world.threats.clear();
        world.noFlyZones.clear();
        world.obstacles.clear();
        world.mapRevision = 99;
        ctx.activeMemberIds.clear();
        ctx.reason = "Mutated";
        noneCtx.reason = "Mutated";

        auto f0 = rec.frameAt(0);
        auto f1 = rec.frameAt(1);
        auto f2 = rec.frameAt(2);
        auto f3 = rec.frameAt(3);
        REQUIRE_TRUE(f0 && f1 && f2 && f3);
        REQUIRE_TRUE(f0->formation.hasContext && f0->formation.appliedFormation == FormationType::Circle);
        REQUIRE_TRUE(f0->formation.activeMemberIds.size() == 5 && f0->formation.reason == "Active Circle");
        REQUIRE_TRUE(f0->uavs.size() == 1 && std::abs(f0->uavs[0].speed - 12.5) < 1e-9 && std::abs(f0->uavs[0].altitude - 45.0) < 1e-9);
        REQUIRE_TRUE(f0->threats.size() == 1 && f0->noFlyZones.size() == 1 && f0->obstacles.size() == 1);

        REQUIRE_TRUE(f1->formation.hasContext && f1->formation.appliedFormation == FormationType::V);
        REQUIRE_TRUE(f1->formation.activeMemberIds.size() == 3 && f1->formation.reason == "Switched to V");

        REQUIRE_TRUE(!f2->formation.hasContext && f2->selectedFormation == FormationType::None);

        REQUIRE_TRUE(f3->formation.hasContext && f3->formation.selectedFormation == FormationType::Circle);
        REQUIRE_TRUE(f3->formation.appliedFormation == FormationType::None);
        REQUIRE_TRUE(f3->formation.reason == "Insufficient healthy UAVs");
    }

    // Test 7 (D3): GUI settings (0.1 s interval, 3600 maxFrames) for 43 s and 600 s runs
    {
        TelemetryRecorder rec43(0.1, 3600);
        rec43.startRecording();
        for (int step = 0; step <= 860; ++step) {
            rec43.recordIfDue(makeSnapshot(step * 0.05, 0, 100.0 - step * 0.01, FormationType::Circle));
        }
        REQUIRE_TRUE(rec43.frameCount() == 431);
        REQUIRE_TRUE(std::abs(rec43.frameAt(0)->timestampSec - 0.0) < 1e-9);
        REQUIRE_TRUE(std::abs(rec43.latestFrame()->timestampSec - 43.0) < 1e-9);

        TelemetryRecorder rec600(0.1, 3600);
        rec600.startRecording();
        for (int step = 0; step <= 12000; ++step) {
            rec600.recordIfDue(makeSnapshot(step * 0.05, 0, 100.0, FormationType::V));
        }
        REQUIRE_TRUE(rec600.frameCount() == 3600);
        REQUIRE_TRUE(rec600.frameAt(0)->timestampSec > 239.9 && rec600.frameAt(0)->timestampSec < 240.2);
        REQUIRE_TRUE(std::abs(rec600.latestFrame()->timestampSec - 600.0) < 1e-9);
    }
    std::cout << "All TelemetryRecorder tests passed!\n";
    return 0;
}