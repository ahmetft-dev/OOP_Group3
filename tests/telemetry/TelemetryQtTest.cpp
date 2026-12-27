#include "telemetry/ChartDashboard.h"
#include "telemetry/ReplayController.h"
#include "telemetry/TelemetryRecorder.h"
#include "telemetry/TelemetryTableModel.h"

#include <QApplication>
#include <cstdlib>
#include <iostream>
#define REQUIRE_TRUE(expr) do { if (!(expr)) { std::cerr << "CHECK FAILED at " << __FILE__ << ":" << __LINE__ << ": " << #expr << "\n"; std::exit(1); } } while (false)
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
    std::cout << "All TelemetryQt tests passed!\n";
    return 0;
}