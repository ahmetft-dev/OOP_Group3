#include "telemetry/ReplayController.h"
#include "telemetry/TelemetryRecorder.h"

#include <cstdlib>
#include <iostream>
#define REQUIRE_TRUE(expr) do { if (!(expr)) { std::cerr << "CHECK FAILED at " << __FILE__ << ":" << __LINE__ << ": " << #expr << "\n"; std::exit(1); } } while (false)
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

        REQUIRE_TRUE(!replay.enterReplay());
        REQUIRE_TRUE(!replay.isInReplayMode());
        REQUIRE_TRUE(!replay.currentFrame().has_value());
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
        REQUIRE_TRUE(replay.enterReplay());
        REQUIRE_TRUE(replay.isInReplayMode());
        REQUIRE_TRUE(replay.totalFrames() == 4);
        REQUIRE_TRUE(replay.currentIndex() == 0);
        REQUIRE_TRUE(replay.currentFrame()->timestampSec == 0.0);

        REQUIRE_TRUE(replay.seek(2));
        REQUIRE_TRUE(replay.currentIndex() == 2);
        REQUIRE_TRUE(replay.currentFrame()->timestampSec == 1.0);
        REQUIRE_TRUE(replay.currentFrame()->uavs[0].position.x == 30.0);

        REQUIRE_TRUE(!replay.seek(99)); // Sinir disi reddedilmeli
        REQUIRE_TRUE(replay.currentIndex() == 2);

        REQUIRE_TRUE(replay.stepBackward());
        REQUIRE_TRUE(replay.currentIndex() == 1);
        REQUIRE_TRUE(replay.stepForward());
        REQUIRE_TRUE(replay.currentIndex() == 2);

        replay.seek(0);
        REQUIRE_TRUE(!replay.stepBackward()); // 0'in gerisine gidemez
        std::cout << "[PASS] enterReplay, seek, stepForward, stepBackward\n";
    }

    // Test 3: play, pause, advance son karede durmali ve tekrar play basa sarmali
    {
        ReplayController replay(rec);
        replay.enterReplay();
        replay.play();
        REQUIRE_TRUE(replay.isPlaying());

        REQUIRE_TRUE(replay.advance()); // 0 -> 1
        REQUIRE_TRUE(replay.advance()); // 1 -> 2
        REQUIRE_TRUE(replay.advance()); // 2 -> 3 (son kare)
        REQUIRE_TRUE(replay.currentIndex() == 3);

        // Son karedeyken advance false donmeli ve otomatik duraklamali
        REQUIRE_TRUE(!replay.advance());
        REQUIRE_TRUE(!replay.isPlaying());

        // Son karedeyken tekrar play denirse 0. kareye donup baslamali
        replay.play();
        REQUIRE_TRUE(replay.isPlaying());
        REQUIRE_TRUE(replay.currentIndex() == 0);

        replay.pause();
        REQUIRE_TRUE(!replay.isPlaying());
        REQUIRE_TRUE(!replay.advance());
        std::cout << "[PASS] play, pause, advance, auto-stop at end\n";
    }

    // Test 4: Hiz sinirlandirma (0.25x - 4.0x) ve exitReplay
    {
        ReplayController replay(rec);
        replay.enterReplay();

        replay.setPlaybackSpeed(0.1);
        REQUIRE_TRUE(replay.playbackSpeed() == 0.25);

        replay.setPlaybackSpeed(10.0);
        REQUIRE_TRUE(replay.playbackSpeed() == 4.0);

        replay.setPlaybackSpeed(2.0);
        REQUIRE_TRUE(replay.playbackSpeed() == 2.0);

        replay.exitReplay();
        REQUIRE_TRUE(!replay.isInReplayMode());
        REQUIRE_TRUE(!replay.isPlaying());
        REQUIRE_TRUE(!replay.currentFrame().has_value());
        std::cout << "[PASS] Playback speed clamping and exitReplay\n";
    }

    // Test D4: advanceBy elapsed-time contract at 0.25x, 1.0x, and 4.0x
    {
        TelemetryRecorder rec(0.1, 3600);
        rec.startRecording();
        for (int i = 0; i <= 200; ++i) { // 0.0 -> 20.0 s
            WorldSnapshot s;
            s.simTimeSec = i * 0.1;
            UAVSnapshot u; u.id = 1; u.batteryPct = 100.0;
            s.uavs.push_back(u);
            rec.recordIfDue(s);
        }
        ReplayController rc(rec);
        for (auto [speed, expectedT] : std::vector<std::pair<double, double>>{{0.25, 1.0}, {1.0, 4.0}, {4.0, 16.0}}) {
            REQUIRE_TRUE(rc.enterReplay());
            rc.setPlaybackSpeed(speed);
            rc.play();
            for (int tick = 0; tick < 40; ++tick) { // 4.0 s real elapsed
                rc.advanceBy(0.1);
            }
            REQUIRE_TRUE(std::abs(rc.currentFrame()->timestampSec - expectedT) < 0.15);
            REQUIRE_TRUE(std::abs(rc.playbackTimeSec() - expectedT) < 1e-6);
        }
    }
    std::cout << "All ReplayController tests passed!\n";
    return 0;
}