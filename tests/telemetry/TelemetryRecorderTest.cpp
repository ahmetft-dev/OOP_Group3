#include "telemetry/TelemetryRecorder.h"

#include <cassert>
#include <iostream>

namespace
{

    WorldSnapshot makeSnapshot(double timeSec, int mapRev, double uavX, double battery)
    {
        WorldSnapshot ws;
        ws.simTimeSec = timeSec;
        ws.mapRevision = mapRev;
        ws.running = true;

        UAVSnapshot u;
        u.id = 1;
        u.type = UAVType::Recon;
        u.position = {uavX, 200.0};
        u.batteryPct = battery;
        ws.uavs.push_back(u);

        ThreatZone t;
        t.id = "R1";
        t.center = {400.0, 300.0};
        t.radius = 60.0;
        t.cost = 40.0;
        ws.threats.push_back(t);

        return ws;
    }

} // namespace

int main()
{
    // Test 1: Kayit baslamadan snapshot eklenmemeli
    {
        TelemetryRecorder rec(0.25, 10);
        assert(!rec.isRecording());
        assert(!rec.recordIfDue(makeSnapshot(0.0, 1, 50.0, 100.0)));
        assert(rec.frameCount() == 0);
        std::cout << "[PASS] Ignores snapshots when not recording\n";
    }

    // Test 2: Kayit araligi (0.25s) ve icerik dogrulamasi
    {
        TelemetryRecorder rec(0.25, 10);
        rec.startRecording();
        assert(rec.recordIfDue(makeSnapshot(0.00, 1, 50.0, 100.0))); // kaydolur
        assert(!rec.recordIfDue(makeSnapshot(0.10, 1, 55.0, 99.0))); // erken, atlanir
        assert(rec.recordIfDue(makeSnapshot(0.25, 2, 60.0, 98.0)));  // kaydolur

        assert(rec.frameCount() == 2);
        auto f1 = rec.frameAt(1);
        assert(f1.has_value());
        assert(f1->mapRevision == 2);
        assert(f1->uavs.size() == 1 && f1->uavs[0].batteryPct == 98.0);
        assert(!rec.frameAt(99).has_value()); // sinir disi guvenli nullopt
        std::cout << "[PASS] Sampling interval, frame data, and bounds check\n";
    }

    // Test 3: Bellek limiti (maxFrames = 3) en eski kareleri dusurmeli (D13)
    {
        TelemetryRecorder rec(0.5, 3);
        rec.startRecording();
        rec.recordIfDue(makeSnapshot(0.0, 1, 10.0, 100.0));
        rec.recordIfDue(makeSnapshot(0.5, 1, 20.0, 95.0));
        rec.recordIfDue(makeSnapshot(1.0, 1, 30.0, 90.0));
        rec.recordIfDue(makeSnapshot(1.5, 1, 40.0, 85.0));
        rec.recordIfDue(makeSnapshot(2.0, 1, 50.0, 80.0));

        assert(rec.frameCount() == 3);
        assert(rec.frameAt(0)->timestampSec == 1.0); // ilk iki kare dustu
        assert(rec.frameAt(2)->timestampSec == 2.0);
        std::cout << "[PASS] Bounded RAM memory policy (maxFrames=3)\n";
    }

    // Test 4: stopRecording ve clear
    {
        TelemetryRecorder rec(0.25, 10);
        rec.startRecording();
        rec.recordIfDue(makeSnapshot(0.0, 1, 10.0, 100.0));
        rec.stopRecording();
        assert(!rec.isRecording());
        assert(!rec.recordIfDue(makeSnapshot(1.0, 1, 20.0, 90.0)));
        rec.clear();
        assert(rec.frameCount() == 0);
        std::cout << "[PASS] stopRecording and clear\n";
    }

    std::cout << "All TelemetryRecorder tests passed!\n";
    return 0;
}