// Role arrival, delivered service and the relay's own mission are separate facts.
#include "navigation/NavigationRuntime.h"

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void check(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

UAVSpec makeSpec(int id, UAVType type, Vec2 position, Vec2 target, double range) {
    UAVSpec spec;
    spec.id = id;
    spec.type = type;
    spec.position = position;
    spec.target = target;
    spec.maxSpeed = 20.0;
    spec.batteryPct = 100.0;
    spec.commRange = range;
    return spec;
}

Scenario makeScenario(Vec2 recon) {
    Scenario scenario;
    scenario.map = {600.0, 400.0, 10.0};
    scenario.base.position = {20.0, 200.0};
    scenario.base.commRange = 150.0;
    scenario.uavs = {
        makeSpec(1, UAVType::Relay, {60.0, 200.0}, {100.0, 300.0}, 200.0),
        makeSpec(2, UAVType::Recon, recon, recon, 100.0)
    };
    return scenario;
}

std::string reasonFor(const RelayReport& report, int uavId) {
    for (const auto& item : report.unserved)
        if (item.uavId == uavId) return item.reason;
    return {};
}

void testRoleServiceAndMission() {
    NavigationRuntime runtime(makeScenario({250.0, 200.0}));
    runtime.start();
    runtime.step(0.05);

    auto report = runtime.relayReport();
    check(report.relays.size() == 1, "One entry per relay aircraft");
    check(report.relays[0].assignedUavId == std::optional<int>(2), "Relay is assigned");
    check(!report.relays[0].roleArrived, "Assignment alone is not arrival");
    check(!report.relays[0].providingService, "Assignment alone is not service");
    check(!report.relays[0].missionCompleted, "Own mission is still open");
    check(reasonFor(report, 2) == "Assigned relay is still on its way", "Waiting reason");

    for (int tick = 0; tick < 600; ++tick) runtime.step(0.05);
    report = runtime.relayReport();
    check(report.relays[0].roleArrived, "Relay reaches its role position");
    check(report.relays[0].providingService, "The remote UAV is served through the relay");
    check(!report.relays[0].missionCompleted,
          "Hovering on the role position does not finish the relay's own mission");
    check(report.unserved.empty(), "Nothing is left unserved");

    // Bring the remote UAV into direct range: release, then fly the own mission.
    // The straight way home passes the hovering relay: routing must go round it.
    runtime.setTarget(2, {100.0, 180.0});
    double closest = 1e9;
    for (int tick = 0; tick < 1200; ++tick) {
        runtime.step(0.05);
        const auto world = runtime.getSnapshot();
        closest = std::min(closest, world.uavs[0].position.distanceTo(world.uavs[1].position));
    }
    check(closest >= 20.0, "Safe distance is kept while going round");
    report = runtime.relayReport();
    check(!report.relays[0].assignedUavId, "Relay released");
    check(!report.relays[0].roleArrived && !report.relays[0].providingService,
          "No role, no role facts");
    check(report.relays[0].missionCompleted, "Own mission finished after release");
    check(runtime.getSnapshot().uavs[1].flightMode == FlightMode::Completed,
          "The returning UAV passes the hovering relay instead of stalling");

    runtime.reset();
    report = runtime.relayReport();
    check(!report.relays[0].assignedUavId && !report.relays[0].missionCompleted,
          "Reset clears the report");
}

void testRecordedReasons() {
    NavigationRuntime tooFar(makeScenario({560.0, 200.0}));
    tooFar.start();
    tooFar.step(0.05);
    check(reasonFor(tooFar.relayReport(), 2) == "No legal relay position within range",
          "Range shortfall is recorded");

    Scenario none = makeScenario({250.0, 200.0});
    none.uavs.erase(none.uavs.begin());
    NavigationRuntime noRelay(none);
    noRelay.start();
    noRelay.step(0.05);
    check(noRelay.relayReport().relays.empty(), "No relay entries without relays");
    check(reasonFor(noRelay.relayReport(), 2) == "No relay aircraft", "Missing relay recorded");

    Scenario drained = makeScenario({250.0, 200.0});
    drained.uavs[0].batteryPct = 22.0;
    NavigationRuntime weak(drained);
    weak.start();
    weak.step(0.05);
    check(reasonFor(weak.relayReport(), 2) == "No free relay with a link and enough battery",
          "Unusable relay recorded");
}

} // namespace

int main() {
    try {
        testRoleServiceAndMission();
        testRecordedReasons();
        std::cout << "Relay report tests passed\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Relay report test failed: " << ex.what() << '\n';
        return 1;
    }
}
