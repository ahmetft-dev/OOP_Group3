#include "telemetry/ChartDashboard.h"
#include "telemetry/RecordedFrame.h"
#include "telemetry/TelemetryTableModel.h"

#include <QApplication>
#include <cassert>
#include <iostream>

static WorldSnapshot makeWorld(double timeSec, double bat1, double spd1,
                               double bat2, double spd2)
{
    WorldSnapshot w;
    w.simTimeSec = timeSec;
    w.running = true;

    UAVSnapshot u1;
    u1.id = 1;
    u1.type = UAVType::Recon;
    u1.position = Vec2{100.0, 200.0};
    u1.speed = spd1;
    u1.altitude = 120.0;
    u1.batteryPct = bat1;
    u1.flightMode = FlightMode::FollowingRoute;
    u1.commStatus = CommStatus::Connected;

    UAVSnapshot u2;
    u2.id = 2;
    u2.type = UAVType::Cargo;
    u2.position = Vec2{300.0, 400.0};
    u2.speed = spd2;
    u2.altitude = 90.0;
    u2.batteryPct = bat2;
    u2.flightMode = FlightMode::Evading;
    u2.commStatus = CommStatus::Relayed;

    w.uavs.push_back(u1);
    w.uavs.push_back(u2);
    return w;
}

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);

    // Test 1: TelemetryTableModel basliklar ve canli snapshot guncellemesi (D08/D09)
    {
        TelemetryTableModel model;
        assert(model.rowCount() == 0);
        assert(model.columnCount() == TelemetryTableModel::ColCount);
        assert(model.headerData(TelemetryTableModel::ColId, Qt::Horizontal).toString() == "ID");
        assert(model.headerData(TelemetryTableModel::ColBattery, Qt::Horizontal).toString() == "Battery");

        model.updateFromSnapshot(makeWorld(1.0, 95.5, 42.0, 88.0, 25.5));
        assert(model.rowCount() == 2);
        assert(model.uavIdAtRow(0) == 1);
        assert(model.uavIdAtRow(1) == 2);
        assert(model.rowForUavId(2) == 1);
        assert(model.data(model.index(0, TelemetryTableModel::ColType)).toString() == "Recon");
        assert(model.data(model.index(0, TelemetryTableModel::ColBattery)).toString() == "95.5%");
        assert(model.data(model.index(1, TelemetryTableModel::ColMode)).toString() == "Evading");
        assert(model.data(model.index(1, TelemetryTableModel::ColComm)).toString() == "Relayed");

        // Ayni satir sayisiyla guncelleme (reset olmadan)
        model.updateFromSnapshot(makeWorld(2.0, 90.0, 40.0, 82.0, 22.0));
        assert(model.data(model.index(0, TelemetryTableModel::ColBattery)).toString() == "90.0%");

        // Replay frame beslemesi + clear
        RecordedFrame frame;
        frame.timestampSec = 3.0;
        frame.uavs = makeWorld(3.0, 75.0, 35.0, 70.0, 20.0).uavs;
        model.updateFromFrame(frame);
        assert(model.data(model.index(1, TelemetryTableModel::ColBattery)).toString() == "70.0%");

        model.clear();
        assert(model.rowCount() == 0);
        std::cout << "[PASS] TelemetryTableModel headers, live update, replay frame, clear\n";
    }

    // Test 2: ChartDashboard coklu UAV gecmisi, UAV degistirme ve sinirli bellek (D10)
    {
        ChartDashboard dashboard(nullptr, 2); // Her UAV icin en fazla 2 ornek
        dashboard.updateFromSnapshot(makeWorld(0.0, 100.0, 30.0, 95.0, 20.0));
        dashboard.updateFromSnapshot(makeWorld(1.0, 96.0, 35.0, 92.0, 22.0));
        dashboard.updateFromSnapshot(makeWorld(2.0, 92.0, 40.0, 89.0, 24.0));

        assert(dashboard.selectedUavId() == 1);
        assert(dashboard.batteryPointCount() == 2); // maxSamples=2 siniri
        assert(dashboard.speedPointCount() == 2);

        dashboard.selectUav(2);
        assert(dashboard.selectedUavId() == 2);
        assert(dashboard.batteryPointCount() == 2);
        assert(dashboard.speedPointCount() == 2);

        dashboard.clear();
        assert(dashboard.selectedUavId() == -1);
        assert(dashboard.batteryPointCount() == 0);
        assert(dashboard.speedPointCount() == 0);
        std::cout << "[PASS] ChartDashboard multi-UAV history, switching, bounded buffer, clear\n";
    }

    std::cout << "All Qt Telemetry tests passed!\n";
    return 0;
}