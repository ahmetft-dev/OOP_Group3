#include "telemetry/ReplayController.h"
#include "telemetry/TelemetryRecorder.h"

#include <cassert>
#include <iostream>

static WorldSnapshot makeSnapshot(double simTimeSec, int uavId, double x, double battery)
{
    WorldSnapshot snap;
    snap.simTimeSec = simTimeSec;
    snap.running = true;

    UAVSnapshot uav;
    uav.id = uavId;
    uav.position = Vec2{x, 0.0};
    uav.batteryPct = battery;
    snap.uavs.push_back(uav);

    return snap;
}

int main()
{
    // Test 1: Bos kayitta replay moduna girilemez
    {
        TelemetryRecorder rec(0.5, 100);
        ReplayController replay(rec);

        assert(!replay.enterReplay());
        assert(!replay.isInReplayMode());
        assert(!replay.currentFrame().has_value());
        std::cout << "[PASS] Empty recorder rejects enterReplay\n";
    }

    // Ortak ornek kayit: 4 kare (t = 0.0, 0.5, 1.0, 1.5)
    TelemetryRecorder rec(0.5, 100);
    rec.startRecording();
    rec.recordIfDue(makeSnapshot(0.0, 1, 10.0, 100.0));
    rec.recordIfDue(makeSnapshot(0.5, 1, 20.0, 95.0));
    rec.recordIfDue(makeSnapshot(1.0, 1, 30.0, 90.0));
    rec.recordIfDue(makeSnapshot(1.5, 1, 40.0, 85.0));
    rec.stopRecording();

    // Test 2: enterReplay, seek (gecerli + gecersiz), stepForward ve stepBackward
    {
        ReplayController replay(rec);
        assert(replay.enterReplay());
        assert(replay.isInReplayMode());
        assert(replay.totalFrames() == 4);
        assert(replay.currentIndex() == 0);
        assert(replay.currentFrame()->timestampSec == 0.0);

        assert(replay.seek(2));
        assert(replay.currentIndex() == 2);
        assert(replay.currentFrame()->timestampSec == 1.0);
        assert(replay.currentFrame()->uavs[0].position.x == 30.0);

        assert(!replay.seek(99)); // Sinir disi reddedilmeli
        assert(replay.currentIndex() == 2);

        assert(replay.stepBackward());
        assert(replay.currentIndex() == 1);
        assert(replay.stepForward());
        assert(replay.currentIndex() == 2);

        replay.seek(0);
        assert(!replay.stepBackward()); // 0'in gerisine gidemez
        std::cout << "[PASS] enterReplay, seek, stepForward, stepBackward\n";
    }

    // Test 3: play, pause, advance son karede durmali ve tekrar play basa sarmali
    {
        ReplayController replay(rec);
        replay.enterReplay();
        replay.play();
        assert(replay.isPlaying());

        assert(replay.advance()); // 0 -> 1
        assert(replay.advance()); // 1 -> 2
        assert(replay.advance()); // 2 -> 3 (son kare)
        assert(replay.currentIndex() == 3);

        // Son karedeyken advance false donmeli ve otomatik duraklamali
        assert(!replay.advance());
        assert(!replay.isPlaying());

        // Son karedeyken tekrar play denirse 0. kareye donup baslamali
        replay.play();
        assert(replay.isPlaying());
        assert(replay.currentIndex() == 0);

        replay.pause();
        assert(!replay.isPlaying());
        assert(!replay.advance());
        std::cout << "[PASS] play, pause, advance, auto-stop at end\n";
    }

    // Test 4: Hiz sinirlandirma (0.25x - 4.0x) ve exitReplay
    {
        ReplayController replay(rec);
        replay.enterReplay();

        replay.setPlaybackSpeed(0.1);
        assert(replay.playbackSpeed() == 0.25);

        replay.setPlaybackSpeed(10.0);
        assert(replay.playbackSpeed() == 4.0);

        replay.setPlaybackSpeed(2.0);
        assert(replay.playbackSpeed() == 2.0);

        replay.exitReplay();
        assert(!replay.isInReplayMode());
        assert(!replay.isPlaying());
        assert(!replay.currentFrame().has_value());
        std::cout << "[PASS] Playback speed clamping and exitReplay\n";
    }

    std::cout << "All ReplayController tests passed!\n";
    return 0;
}