#include "telemetry/TelemetryRecorder.h"

#include <cassert>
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
        assert(!rec.isRecording());
        assert(!rec.recordIfDue(makeSnapshot(0.0, 0, 100.0, FormationType::None)));
        assert(rec.frameCount() == 0);
        assert(!rec.latestFrame().has_value());
    }

    // Test 2: 0.25 sn ornekleme, ayni zamana cift ornek engeli ve sinir kontrolu
    {
        TelemetryRecorder rec(0.25, 100);
        rec.startRecording();
        assert(rec.recordIfDue(makeSnapshot(0.0, 0, 100.0, FormationType::None)));
        assert(!rec.recordIfDue(makeSnapshot(0.0, 0, 99.9, FormationType::None)));
        assert(!rec.recordIfDue(makeSnapshot(0.10, 0, 99.5, FormationType::None)));
        assert(rec.recordIfDue(makeSnapshot(0.25, 0, 99.0, FormationType::None)));
        assert(rec.frameCount() == 2);
        assert(!rec.frameAt(2).has_value());
        assert(std::abs(rec.latestFrame()->timestampSec - 0.25) < 1e-9);
    }

    // Test 3: Kapasite dolunca yalnizca en eski kare atilmali (D13)
    {
        TelemetryRecorder rec(0.25, 3);
        rec.startRecording();
        for (int i = 0; i < 5; ++i) {
            assert(rec.recordIfDue(makeSnapshot(i * 0.25, i, 100.0 - i, FormationType::None)));
        }
        assert(rec.frameCount() == 3);
        assert(std::abs(rec.frameAt(0)->timestampSec - 0.50) < 1e-9);
        assert(std::abs(rec.frameAt(2)->timestampSec - 1.00) < 1e-9);
    }

    // Test 4 (D1): 41 sn -> Pause -> Resume -> 43 sn sirasinda t=0 gecmisi korunmali
    {
        TelemetryRecorder rec(0.25, 3600);
        rec.startRecording();
        for (int step = 0; step <= 820; ++step) { // 0.00 -> 41.00 s (dt = 0.05)
            rec.recordIfDue(makeSnapshot(step * 0.05, 0, 100.0 - step * 0.02, FormationType::Circle));
        }
        const std::size_t countAt41 = rec.frameCount();
        assert(countAt41 == 165); // 0.00, 0.25, ..., 41.00
        assert(std::abs(rec.frameAt(0)->timestampSec - 0.0) < 1e-9);

        rec.stopRecording(); // Pause
        assert(!rec.recordIfDue(makeSnapshot(41.25, 0, 80.0, FormationType::V)));

        rec.resumeRecording(); // Start (gecmisi silmez)
        rec.resumeRecording(); // Tekrarli cagri zararsiz
        for (int step = 821; step <= 860; ++step) { // 41.05 -> 43.00 s
            rec.recordIfDue(makeSnapshot(step * 0.05, 1, 100.0 - step * 0.02, FormationType::V));
        }

        assert(rec.frameCount() > countAt41);
        assert(std::abs(rec.frameAt(0)->timestampSec - 0.0) < 1e-9);
        assert(std::abs(rec.latestFrame()->timestampSec - 43.0) < 1e-6);
        assert(rec.frameAt(0)->selectedFormation == FormationType::Circle);
        assert(rec.latestFrame()->selectedFormation == FormationType::V);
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

        assert(rec.recordIfDue(world, ctx));

        // Canli dunyayi degistir ve ikinci kareyi kaydet
        world.simTimeSec = 1.0;
        world.mapRevision = 2;
        world.formation = FormationType::V;
        world.uavs[0].batteryPct = 50.0;
        ZoneSpec obs2 = obs1;
        obs2.id = "obs_2";
        world.obstacles.push_back(obs2);
        assert(rec.recordIfDue(world)); // Tek parametreli eski cagri uyumlulugu

        auto f0 = rec.frameAt(0);
        auto f1 = rec.frameAt(1);
        assert(f0.has_value() && f1.has_value());
        assert(f0->obstacles.size() == 1 && f0->obstacles[0].id == "obs_1");
        assert(f0->formation.hasContext);
        assert(f0->formation.appliedFormation == FormationType::Circle);
        assert(f0->formation.activeMemberIds.size() == 5);
        assert(std::abs(f0->uavs[0].batteryPct - 95.0) < 1e-9);

        assert(f1->obstacles.size() == 2);
        assert(!f1->formation.hasContext);
        assert(f1->selectedFormation == FormationType::V);
        assert(rec.framesUpTo(0).size() == 1);
        assert(rec.framesUpTo(1).size() == 2);
    }

    std::cout << "All TelemetryRecorder tests passed!\n";
    return 0;
}