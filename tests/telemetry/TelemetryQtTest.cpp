#include "telemetry/ChartDashboard.h"
#include "telemetry/ReplayController.h"
#include "telemetry/TelemetryRecorder.h"
#include "telemetry/TelemetryTableModel.h"

#include <QApplication>
#include <cstdlib>
#include <QElapsedTimer>
#include <algorithm>
#include <iostream>
#define REQUIRE_TRUE(expr) do { if (!(expr)) { std::cerr << "CHECK FAILED at " << __FILE__ << ":" << __LINE__ << ": " << #expr << "\n"; std::exit(1); } } while (false)
#include <QElapsedTimer>
#include <algorithm>
#include <iostream>

namespace {
WorldSnapshot makeWorld(double t, double bat1, double spd1, double bat2, double spd2) {
    WorldSnapshot snap;
    snap.simTimeSec = t;
    snap.mapRevision = 1;

    UAVSnapshot u1;
    u1.id = 1;
    u1.type = UAVType::Recon;
    u1.position = {10.0 + t * 5.0, 20.0};
    u1.speed = spd1;
    u1.batteryPct = bat1;
    u1.flightMode = FlightMode::FollowingRoute;
    u1.commStatus = CommStatus::Connected;

    UAVSnapshot u2;
    u2.id = 2;
    u2.type = UAVType::Cargo;
    u2.position = {50.0 + t * 2.0, 60.0};
    u2.speed = spd2;
    u2.batteryPct = bat2;
    u2.flightMode = FlightMode::FollowingRoute;
    u2.commStatus = CommStatus::Relayed;

    snap.uavs.push_back(u1);
    snap.uavs.push_back(u2);
    return snap;
}
} // namespace

int main(int argc, char *argv[]) {
    QApplication app(argc, argv);

    // Test 1: TelemetryTableModel canli + replay tutarliligi
    {
        TelemetryTableModel model;
        REQUIRE_TRUE(model.rowCount() == 0);
        model.updateFromSnapshot(makeWorld(1.0, 90.0, 30.0, 85.0, 20.0));
        REQUIRE_TRUE(model.rowCount() == 2);
        REQUIRE_TRUE(model.uavIdAtRow(0) == 1);
        REQUIRE_TRUE(model.rowForUavId(2) == 1);

        model.clear();
        REQUIRE_TRUE(model.rowCount() == 0);
    }

    // Test 2 (D2/D5): ChartDashboard ileri -> geri -> ayni kare -> ileri seek ve canli/replay izolasyonu
    {
        TelemetryRecorder rec(0.5, 100);
        rec.startRecording();
        ChartDashboard chart;

        for (int i = 0; i < 5; ++i) {
            auto w = makeWorld(i * 0.5, 100.0 - i * 2.0, 20.0 + i, 95.0 - i, 15.0 + i);
            rec.recordIfDue(w);
            chart.updateFromSnapshot(w);
        }

        REQUIRE_TRUE(!chart.isInReplayView());
        REQUIRE_TRUE(chart.batteryPointCount() == 5);
        chart.selectUav(2);
        REQUIRE_TRUE(chart.selectedUavId() == 2);

        ReplayController replay(rec);
        REQUIRE_TRUE(replay.enterReplay());

        // Ileri (son kare = 4) -> 5 nokta
        REQUIRE_TRUE(replay.seek(4));
        chart.updateFromReplayWindow(rec, replay.currentIndex());
        REQUIRE_TRUE(chart.isInReplayView());
        REQUIRE_TRUE(chart.selectedUavId() == 2);
        REQUIRE_TRUE(chart.batteryPointCount() == 5);

        // Geri seek (kare 1) -> yalnizca 0..1 (2 nokta, gelecek kalmamali)
        REQUIRE_TRUE(replay.seek(1));
        chart.updateFromReplayWindow(rec, replay.currentIndex());
        REQUIRE_TRUE(chart.batteryPointCount() == 2);
        REQUIRE_TRUE(chart.speedPointCount() == 2);

        // Ayni kareye tekrar seek -> cift nokta eklenmemeli
        chart.updateFromFrame(*replay.currentFrame());
        REQUIRE_TRUE(chart.batteryPointCount() == 2);

        // Gecersiz seek mevcut kareyi bozmamali ve canliya atlamamali
        REQUIRE_TRUE(!replay.seek(999));
        REQUIRE_TRUE(replay.currentIndex() == 1);
        REQUIRE_TRUE(chart.isInReplayView());

        // Tekrar ileri (kare 3) -> 4 nokta
        REQUIRE_TRUE(replay.seek(3));
        chart.updateFromReplayWindow(rec, replay.currentIndex());
        REQUIRE_TRUE(chart.batteryPointCount() == 4);

        // Replay'den cikinca canli grafik (5 nokta) korunmali
        replay.exitReplay();
        chart.exitReplayView();
        REQUIRE_TRUE(!chart.isInReplayView());
        REQUIRE_TRUE(chart.selectedUavId() == 2);
        REQUIRE_TRUE(chart.batteryPointCount() == 5);

        // Reset / yeni senaryo temizligi
        chart.clear();
        REQUIRE_TRUE(chart.batteryPointCount() == 0);
        REQUIRE_TRUE(chart.selectedUavId() == -1);
    }

    // Test 5 (D2): Multi-UAV replay seeks, single-signal U3->U4 switch, live return, empty/removed UAV
    {
        auto makeMultiSnap = [](double t) {
            WorldSnapshot s;
            s.simTimeSec = t;
            s.formation = FormationType::Circle;
            for (int id : {3, 4, 5}) {
                UAVSnapshot u;
                u.id = id;
                u.batteryPct = 100.0 - t * 2.0 - id;
                u.speed = 10.0 + id;
                u.altitude = 0.0;
                s.uavs.push_back(u);
            }
            return s;
        };

        TelemetryRecorder rec(0.5, 100);
        rec.startRecording();
        ChartDashboard chart;

        int sigCount = 0;
        int lastSigId = -1;
        QObject::connect(&chart, &ChartDashboard::uavSelectionChanged,
                         [&](int id) { ++sigCount; lastSigId = id; });

        for (int i = 0; i < 5; ++i) {
            auto s = makeMultiSnap(static_cast<double>(i));
            REQUIRE_TRUE(rec.recordIfDue(s));
            chart.updateFromSnapshot(s);
        }

        chart.selectUav(3);
        sigCount = 0;
        chart.selectUav(4);
        REQUIRE_TRUE(sigCount == 1 && lastSigId == 4);
        chart.selectUav(4); // Same UAV: must not re-emit
        REQUIRE_TRUE(sigCount == 1);

        // last -> first -> middle -> first via updateFromReplayWindow and updateFromReplayFrames
        chart.updateFromReplayWindow(rec, 4);
        REQUIRE_TRUE(chart.isInReplayView() && chart.batteryPointCount() == 5);
        chart.updateFromReplayWindow(rec, 0);
        REQUIRE_TRUE(chart.batteryPointCount() == 1);
        chart.updateFromReplayFrames(rec.framesUpTo(2));
        REQUIRE_TRUE(chart.batteryPointCount() == 3);
        chart.updateFromReplayFrames(rec.framesUpTo(0));
        REQUIRE_TRUE(chart.batteryPointCount() == 1);

        // Switch UAV during replay
        chart.selectUav(3);
        REQUIRE_TRUE(sigCount == 2 && lastSigId == 3 && chart.batteryPointCount() == 1);

        // Return to live via exitReplayView()
        chart.exitReplayView();
        REQUIRE_TRUE(!chart.isInReplayView() && chart.selectedUavId() == 3 && chart.batteryPointCount() == 5);
        chart.selectUav(4);
        REQUIRE_TRUE(chart.batteryPointCount() == 5);

        // Return to live directly via updateFromSnapshot() + duplicate timestamp guard
        chart.updateFromReplayWindow(rec, 0);
        REQUIRE_TRUE(chart.isInReplayView() && chart.batteryPointCount() == 1);
        auto s5 = makeMultiSnap(5.0);
        chart.updateFromSnapshot(s5);
        REQUIRE_TRUE(!chart.isInReplayView() && chart.batteryPointCount() == 6);
        chart.updateFromSnapshot(s5);
        REQUIRE_TRUE(chart.batteryPointCount() == 6);

        // Removed UAV fallback and empty replay window reset
        RecordedFrame only5;
        only5.timestampSec = 0.0;
        UAVSnapshot u5;
        u5.id = 5;
        u5.batteryPct = 80.0;
        only5.uavs.push_back(u5);
        chart.updateFromReplayFrames({only5});
        REQUIRE_TRUE(chart.selectedUavId() == 5);

        chart.updateFromReplayFrames({});
        REQUIRE_TRUE(chart.selectedUavId() == -1 && chart.batteryPointCount() == 0);
    }

    // Test 6 (D3): TelemetryTableModel altitude fallback, unordered IDs (10, 3, 7), live == replay
    {
        WorldSnapshot snap;
        snap.simTimeSec = 12.0;
        UAVSnapshot u10; u10.id = 10; u10.altitude = 0.0;  u10.batteryPct = 90.0; u10.speed = 8.0;
        UAVSnapshot u3;  u3.id  = 3;  u3.altitude  = 42.5; u3.batteryPct  = 75.0; u3.speed = 11.0;
        UAVSnapshot u7;  u7.id  = 7;  u7.altitude  = -5.0; u7.batteryPct  = 60.0; u7.speed = 5.0;
        snap.uavs = {u10, u3, u7};

        RecordedFrame frame;
        frame.timestampSec = snap.simTimeSec;
        frame.uavs = snap.uavs;

        TelemetryTableModel liveModel;
        TelemetryTableModel replayModel;
        liveModel.updateFromSnapshot(snap);
        replayModel.updateFromFrame(frame);

        REQUIRE_TRUE(liveModel.rowCount() == 3 && replayModel.rowCount() == 3);
        REQUIRE_TRUE(liveModel.data(liveModel.index(0, TelemetryTableModel::ColAltitude)).toString() == QStringLiteral("\u2014"));
        REQUIRE_TRUE(liveModel.data(liveModel.index(1, TelemetryTableModel::ColAltitude)).toString() == QStringLiteral("42.5 m"));
        REQUIRE_TRUE(liveModel.data(liveModel.index(2, TelemetryTableModel::ColAltitude)).toString() == QStringLiteral("\u2014"));

        for (int r = 0; r < liveModel.rowCount(); ++r) {
            for (int c = 0; c < liveModel.columnCount(); ++c) {
                REQUIRE_TRUE(liveModel.data(liveModel.index(r, c)) == replayModel.data(replayModel.index(r, c)));
            }
        }
    }
    // Test 7 (Perf Benchmark): 5 UAVs, 90 s (1800 steps @ 0.05 s) + 20/200/400/600 sample latency
    {
        auto make5 = [](double t) {
            WorldSnapshot s;
            s.simTimeSec = t;
            s.formation = FormationType::Circle;
            for (int id = 1; id <= 5; ++id) {
                UAVSnapshot u;
                u.id = id;
                u.batteryPct = std::max(0.0, 100.0 - t * 0.4 - id);
                u.speed = 15.0 + id * 2.0 + std::sin(t + id) * 3.0;
                u.altitude = 30.0;
                s.uavs.push_back(u);
            }
            return s;
        };

        ChartDashboard runChart;
        QElapsedTimer totalTimer;
        totalTimer.start();
        double seg0_5 = 0.0, seg25_30 = 0.0, seg30_35 = 0.0, seg85_90 = 0.0;
        for (int step = 0; step < 1800; ++step) {
            QElapsedTimer stepTimer;
            stepTimer.start();
            runChart.updateFromSnapshot(make5(step * 0.05));
            const double ms = stepTimer.nsecsElapsed() / 1e6;
            if (step < 100) seg0_5 += ms;
            else if (step >= 500 && step < 600) seg25_30 += ms;
            else if (step >= 600 && step < 700) seg30_35 += ms;
            else if (step >= 1700 && step < 1800) seg85_90 += ms;
        }
        const double total90Ms = totalTimer.nsecsElapsed() / 1e6;
        REQUIRE_TRUE(runChart.batteryPointCount() == 600 && runChart.speedPointCount() == 600);
        std::cout << "[BENCH-90S] total=" << total90Ms << " ms | 0-5s=" << seg0_5
                  << " ms | 25-30s=" << seg25_30 << " ms | 30-35s=" << seg30_35
                  << " ms | 85-90s=" << seg85_90 << " ms\n";

        for (int n : {20, 200, 400, 600}) {
            ChartDashboard c;
            for (int i = 0; i < n; ++i) c.updateFromSnapshot(make5(i * 0.05));
            REQUIRE_TRUE(c.batteryPointCount() == n);
            const double lastT = (n - 1) * 0.05;
            for (int w = 0; w < 5; ++w) c.updateFromSnapshot(make5(lastT)); // warmup
            std::vector<double> samplesMs;
            samplesMs.reserve(40);
            for (int r = 0; r < 40; ++r) {
                QElapsedTimer t;
                t.start();
                c.updateFromSnapshot(make5(lastT));
                samplesMs.push_back(t.nsecsElapsed() / 1e6);
            }
            std::sort(samplesMs.begin(), samplesMs.end());
            const double med = samplesMs[samplesMs.size() / 2];
            const double p95 = samplesMs[static_cast<std::size_t>(samplesMs.size() * 0.95)];
            const double worst = samplesMs.back();
            std::cout << "[BENCH-N=" << n << "] median=" << med << " ms | p95=" << p95
                      << " ms | max=" << worst << " ms\n";
        }
    }
    // Test 8 (Series Values & 390s Replay): exact X/Y verification, 601+ eviction, NaN reject, 390s window
    {
        ChartDashboard c;
        REQUIRE_TRUE(c.batteryPoints().isEmpty() && c.speedPoints().isEmpty());

        // Single sample + exact X/Y check
        WorldSnapshot s0;
        s0.simTimeSec = 1.5;
        UAVSnapshot a; a.id = 1; a.batteryPct = 91.5; a.speed = 14.25;
        UAVSnapshot b; b.id = 2; b.batteryPct = 82.0; b.speed = 21.0;
        s0.uavs = {a, b};
        c.updateFromSnapshot(s0);
        auto bp = c.batteryPoints();
        auto sp = c.speedPoints();
        REQUIRE_TRUE(bp.size() == 1 && sp.size() == 1);
        REQUIRE_TRUE(std::abs(bp[0].x() - 1.5) < 1e-9 && std::abs(bp[0].y() - 91.5) < 1e-9);
        REQUIRE_TRUE(std::abs(sp[0].x() - 1.5) < 1e-9 && std::abs(sp[0].y() - 14.25) < 1e-9);

        // Same timestamp overwrites Y in place; NaN timestamp rejected
        s0.uavs[0].batteryPct = 90.0;
        s0.uavs[0].speed = 18.0;
        c.updateFromSnapshot(s0);
        REQUIRE_TRUE(c.batteryPoints().size() == 1 && std::abs(c.batteryPoints()[0].y() - 90.0) < 1e-9);
        REQUIRE_TRUE(std::abs(c.speedPoints()[0].y() - 18.0) < 1e-9);

        WorldSnapshot badT = s0;
        badT.simTimeSec = std::numeric_limits<double>::quiet_NaN();
        c.updateFromSnapshot(badT);
        REQUIRE_TRUE(c.batteryPoints().size() == 1);

        // 601+ unique timestamps: oldest evicted, exact first/last X/Y verified
        c.clear();
        for (int i = 0; i < 605; ++i) {
            WorldSnapshot s;
            s.simTimeSec = i * 0.05;
            UAVSnapshot u1; u1.id = 1; u1.batteryPct = 100.0 - i * 0.1; u1.speed = 10.0 + i * 0.05;
            s.uavs = {u1};
            c.updateFromSnapshot(s);
        }
        const auto savedLiveBat = c.batteryPoints();
        const auto savedLiveSpd = c.speedPoints();
        REQUIRE_TRUE(savedLiveBat.size() == 600 && savedLiveSpd.size() == 600);
        REQUIRE_TRUE(std::abs(savedLiveBat.front().x() - 5 * 0.05) < 1e-9);
        REQUIRE_TRUE(std::abs(savedLiveBat.back().x() - 604 * 0.05) < 1e-9);
        REQUIRE_TRUE(std::abs(savedLiveSpd.back().y() - (10.0 + 604 * 0.05)) < 1e-9);

        // 390 s recording at 0.1 s / 3600 frames -> [30.1 s .. 390.0 s]
        TelemetryRecorder rec390(0.1, 3600);
        rec390.startRecording();
        for (int step = 0; step <= 7800; ++step) { // 0.00 -> 390.00 s (dt = 0.05)
            WorldSnapshot s;
            s.simTimeSec = step * 0.05;
            UAVSnapshot u1; u1.id = 1; u1.batteryPct = 80.0; u1.speed = 12.0;
            s.uavs = {u1};
            rec390.recordIfDue(s);
        }
        REQUIRE_TRUE(rec390.frameCount() == 3600);
        REQUIRE_TRUE(std::abs(rec390.frameAt(0)->timestampSec - 30.1) < 1e-6);
        REQUIRE_TRUE(std::abs(rec390.latestFrame()->timestampSec - 390.0) < 1e-6);

        c.updateFromReplayWindow(rec390, 3599);
        REQUIRE_TRUE(c.isInReplayView() && c.batteryPoints().size() == 600);
        REQUIRE_TRUE(std::abs(c.batteryPoints().back().x() - 390.0) < 1e-6);

        // Same count, different UAV IDs in replay ({10, 20}) must update selector and selection
        RecordedFrame diffIds;
        diffIds.timestampSec = 1.0;
        UAVSnapshot u10; u10.id = 10; u10.batteryPct = 70.0; u10.speed = 9.0;
        UAVSnapshot u20; u20.id = 20; u20.batteryPct = 60.0; u20.speed = 11.0;
        diffIds.uavs = {u10, u20};
        c.updateFromReplayFrames({diffIds});
        REQUIRE_TRUE(c.selectedUavId() == 10 && c.batteryPoints().size() == 1);

        // Exit replay -> exact saved live points restored verbatim
        c.exitReplayView();
        REQUIRE_TRUE(!c.isInReplayView() && c.selectedUavId() == 1);
        REQUIRE_TRUE(c.batteryPoints() == savedLiveBat);
        REQUIRE_TRUE(c.speedPoints() == savedLiveSpd);

        // Next live step appends & evicts oldest
        WorldSnapshot nextLive;
        nextLive.simTimeSec = 605 * 0.05;
        UAVSnapshot u1Next; u1Next.id = 1; u1Next.batteryPct = 35.0; u1Next.speed = 25.0;
        nextLive.uavs = {u1Next};
        c.updateFromSnapshot(nextLive);
        REQUIRE_TRUE(c.batteryPoints().size() == 600);
        REQUIRE_TRUE(std::abs(c.batteryPoints().front().x() - 6 * 0.05) < 1e-9);
        REQUIRE_TRUE(std::abs(c.batteryPoints().back().x() - 605 * 0.05) < 1e-9);
    }
    std::cout << "All TelemetryQt tests passed!\n";
    return 0;
}