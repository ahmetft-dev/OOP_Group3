#include "core/SimulationEngine.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool near(double a, double b) {
    return std::abs(a - b) < 1e-9;
}

template <typename Exception, typename Operation>
void expectException(Operation operation) {
    try {
        operation();
    } catch (const Exception&) {
        return;
    }
    throw std::runtime_error("The engine should have rejected the operation.");
}

UAVSpec drone(int id, UAVType type, Vec2 position) {
    UAVSpec spec;
    spec.id = id;
    spec.type = type;
    spec.position = position;
    spec.maxSpeed = 24.0;
    spec.batteryPct = 90.0;
    spec.commRange = 140.0;
    spec.target = {140.0, 100.0};
    return spec;
}

Scenario makeScenario() {
    Scenario scenario;
    scenario.map = {300.0, 200.0, 10.0};
    scenario.base = {{15.0, 15.0}, 100.0};
    scenario.uavs = {
        drone(21, UAVType::Recon, {20.0, 20.0}),
        drone(42, UAVType::Cargo, {30.0, 40.0}),
        drone(63, UAVType::Relay, {40.0, 60.0})
    };
    scenario.obstacles = {{"wall", ZoneShape::Rectangle, {70.0, 70.0}, 10.0, 15.0, 0.0}};
    scenario.radarZones = {{"radar-start", {160.0, 120.0}, 12.0, 2.0}};
    scenario.noFlyZones = {{"restricted-start", ZoneShape::Circle, {100.0, 80.0}, 0.0, 0.0, 10.0}};
    scenario.formation = FormationType::V;
    return scenario;
}

void testRunLoop() {
    SimulationEngine engine(makeScenario());
    const WorldSnapshot initial = engine.getSnapshot();
    check(!engine.isRunning() && !initial.running && initial.simTimeSec == 0.0 && initial.mapRevision == 0,
          "The engine should start paused at time and revision zero.");
    check(initial.uavs.size() == 3 && initial.uavs[0].type == UAVType::Recon &&
          initial.uavs[1].type == UAVType::Cargo && initial.uavs[2].type == UAVType::Relay,
          "The engine should instantiate the scenario UAV types in order.");
    check(initial.map.cellSize == 10.0 && initial.base.commRange == 100.0 &&
          initial.obstacles.size() == 1 && initial.threats.size() == 1 && initial.noFlyZones.size() == 1,
          "The snapshot should include the initial map, base, and zones.");

    engine.step(0.5);
    check(engine.getSnapshot().simTimeSec == 0.0 && engine.getSnapshot().uavs[0].batteryPct == 90.0,
          "Stepping a paused engine should leave time and batteries unchanged.");
    engine.start();
    engine.step(0.05);
    engine.step(0.05);
    const WorldSnapshot running = engine.getSnapshot();
    check(engine.isRunning() && running.running && near(running.simTimeSec, 0.10),
          "A running engine should accumulate both time steps.");
    for (const UAVSnapshot& uav : running.uavs) {
        check(uav.batteryPct < 90.0, "The engine should update every UAV during a running step.");
    }

    engine.pause();
    engine.step(1.0);
    check(!engine.isRunning() && near(engine.getSnapshot().simTimeSec, 0.10) &&
          engine.getSnapshot().uavs[2].batteryPct == running.uavs[2].batteryPct,
          "Pausing should freeze the current time and battery charge.");
    engine.start();
    engine.step(0.05);
    check(near(engine.getSnapshot().simTimeSec, 0.15), "Starting again should resume from the paused time.");
}

void testCommandsAndReset() {
    Scenario scenario = makeScenario();
    SimulationEngine engine(scenario);
    scenario.uavs.clear();
    scenario.radarZones.clear();

    engine.setTarget(42, {50.0, 35.0});
    engine.changeFormation(FormationType::Circle);
    check(engine.getSnapshot().mapRevision == 0, "A target or formation change should not revise the map.");
    engine.addThreat({"radar-new", {180.0, 80.0}, 8.0, 1.0});
    check(engine.getSnapshot().mapRevision == 1, "Adding a threat should increment the map revision.");
    engine.addNoFlyZone({"restricted-new", ZoneShape::Rectangle, {90.0, 40.0}, 14.0, 11.0, 0.0});

    WorldSnapshot changed = engine.getSnapshot();
    check(changed.mapRevision == 2 && changed.threats.size() == 2 && changed.noFlyZones.size() == 2,
          "Both map changes should appear in the snapshot.");
    check(changed.formation == FormationType::Circle && changed.uavs[1].target.x == 50.0 &&
          changed.uavs[0].target.x == 140.0, "Commands should change only the selected UAV and formation.");
    changed.uavs[1].target.x = -1.0;
    changed.noFlyZones.clear();
    check(engine.getSnapshot().uavs[1].target.x == 50.0 && engine.getSnapshot().noFlyZones.size() == 2,
          "Editing a snapshot should never change the engine.");

    engine.start();
    engine.step(36.0);
    engine.reset();
    const WorldSnapshot restored = engine.getSnapshot();
    check(!restored.running && restored.simTimeSec == 0.0 && restored.mapRevision == 0,
          "Reset should pause the engine and clear time and revision.");
    check(restored.formation == FormationType::V && restored.uavs.size() == 3 &&
          restored.uavs[1].target.x == 140.0 && near(restored.uavs[1].batteryPct, 90.0),
          "Reset should recreate the original UAVs and formation from its own scenario copy.");
    check(restored.obstacles.size() == 1 && restored.threats.size() == 1 && restored.noFlyZones.size() == 1,
          "Reset should restore the original map zones.");
}

void testInvalidInputs() {
    SimulationEngine engine(makeScenario());
    engine.start();
    const double infinity = std::numeric_limits<double>::infinity();
    expectException<std::invalid_argument>([&] { engine.step(0.0); });
    expectException<std::invalid_argument>([&] { engine.step(infinity); });
    expectException<std::out_of_range>([&] { engine.setTarget(99, {50.0, 35.0}); });
    expectException<std::invalid_argument>([&] { engine.setTarget(42, {300.0, 15.0}); });
    expectException<std::invalid_argument>([&] { engine.addThreat({"wall", {80.0, 80.0}, 10.0, 1.0}); });
    expectException<std::invalid_argument>([&] { engine.addThreat({"bad-cost", {80.0, 80.0}, 10.0, -1.0}); });
    expectException<std::invalid_argument>([&] {
        engine.addNoFlyZone({"bad-circle", ZoneShape::Circle, {80.0, 80.0}, 0.0, 0.0, -1.0});
    });
    expectException<std::invalid_argument>([&] { engine.changeFormation(static_cast<FormationType>(42)); });

    const WorldSnapshot unchanged = engine.getSnapshot();
    check(unchanged.simTimeSec == 0.0 && unchanged.uavs[1].batteryPct == 90.0 &&
          unchanged.uavs[1].target.x == 140.0 && unchanged.formation == FormationType::V &&
          unchanged.mapRevision == 0 && unchanged.threats.size() == 1 && unchanged.noFlyZones.size() == 1,
          "Invalid commands should leave the simulation state unchanged.");

    Scenario duplicate = makeScenario();
    duplicate.uavs[1].id = duplicate.uavs[0].id;
    expectException<std::invalid_argument>([&] { SimulationEngine rejected(duplicate); });

    Scenario unknown = makeScenario();
    unknown.uavs[0].type = static_cast<UAVType>(42);
    expectException<std::invalid_argument>([&] { SimulationEngine rejected(unknown); });
}

} // namespace

int main() {
    testRunLoop();
    testCommandsAndReset();
    testInvalidInputs();
}
