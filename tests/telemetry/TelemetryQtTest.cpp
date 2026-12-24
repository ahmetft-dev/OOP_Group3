#include "telemetry/ChartDashboard.h"
#include "telemetry/ReplayController.h"
#include "telemetry/TelemetryRecorder.h"
#include "telemetry/TelemetryTableModel.h"

#include <QApplication>
#include <cassert>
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
        assert(model.rowCount() == 0);
        model.updateFromSnapshot(makeWorld(1.0, 90.0, 30.0, 85.0, 20.0));
        assert(model.rowCount() == 2);
        assert(model.uavIdAtRow(0) == 1);
        assert(model.rowForUavId(2) == 1);

        model.clear();
        assert(model.rowCount() == 0);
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

        assert(!chart.isInReplayView());
        assert(chart.batteryPointCount() == 5);
        chart.selectUav(2);
        assert(chart.selectedUavId() == 2);

        ReplayController replay(rec);
        assert(replay.enterReplay());

        // Ileri (son kare = 4) -> 5 nokta
        assert(replay.seek(4));
        chart.updateFromReplayWindow(rec, replay.currentIndex());
        assert(chart.isInReplayView());
        assert(chart.selectedUavId() == 2);
        assert(chart.batteryPointCount() == 5);

        // Geri seek (kare 1) -> yalnizca 0..1 (2 nokta, gelecek kalmamali)
        assert(replay.seek(1));
        chart.updateFromReplayWindow(rec, replay.currentIndex());
        assert(chart.batteryPointCount() == 2);
        assert(chart.speedPointCount() == 2);

        // Ayni kareye tekrar seek -> cift nokta eklenmemeli
        chart.updateFromFrame(*replay.currentFrame());
        assert(chart.batteryPointCount() == 2);

        // Gecersiz seek mevcut kareyi bozmamali ve canliya atlamamali
        assert(!replay.seek(999));
        assert(replay.currentIndex() == 1);
        assert(chart.isInReplayView());

        // Tekrar ileri (kare 3) -> 4 nokta
        assert(replay.seek(3));
        chart.updateFromReplayWindow(rec, replay.currentIndex());
        assert(chart.batteryPointCount() == 4);

        // Replay'den cikinca canli grafik (5 nokta) korunmali
        replay.exitReplay();
        chart.exitReplayView();
        assert(!chart.isInReplayView());
        assert(chart.selectedUavId() == 2);
        assert(chart.batteryPointCount() == 5);

        // Reset / yeni senaryo temizligi
        chart.clear();
        assert(chart.batteryPointCount() == 0);
        assert(chart.selectedUavId() == -1);
    }

    std::cout << "All TelemetryQt tests passed!\n";
    return 0;
}