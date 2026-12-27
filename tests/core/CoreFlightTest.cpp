#include "CoreCheck.h"
#include "core/SimulationEngine.h"
#include "io/ScenarioLoader.h"
#include "navigation/NavigationService.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>

// Test-only access to the current arc. No per-frame diagnostic fields in
// snapshots, no file I/O in the runtime, and no mutable test hooks.
struct CoreFlightProbe {
    std::ofstream csv;
    int stops = 0;
    int safetyStops = 0;
    int steps = 0;

    explicit CoreFlightProbe(const char* output) {
        if (!output) return;
        csv.exceptions(std::ios::failbit | std::ios::badbit);
        csv.open(output);
        csv << std::setprecision(16)
            << "scenario,formation,t,dt,id,mode,x,y,heading,speed,requested,vx,vy,avoidance,"
               "wp_x,wp_y,approach,brake,entry_x,entry_y,exit_x,exit_y,on_arc,target_x,target_y,"
               "battery,revision,stop,reason\n";
    }

    void checkStep(const std::string& name, const SimulationEngine& engine, const Scenario& scene,
                   const WorldSnapshot& before, const std::vector<SteeringCommand>& commands,
                   double dt, bool closure = false) {
        const auto after = engine.getSnapshot();
        for (std::size_t i = 0; i < after.uavs.size(); ++i) {
            const auto& a = before.uavs.at(i);
            const auto& b = after.uavs[i];
            const auto& spec = scene.uavs.at(i);
            CORE_CHECK(a.id == b.id && b.id == spec.id);
            const bool limitExceeded = std::abs(b.speed - a.speed) > spec.maxAcceleration * dt + 1e-6;
            const bool safety = closure && limitExceeded && b.speed == 0.0 &&
                (b.emergencyReason || (b.routeIssue && b.routeIssue->find("Safety stop:") == 0));
            const bool arrival = a.speed > 0.0 && b.speed == 0.0 && b.flightMode == FlightMode::Completed;
            if (csv.is_open()) {
                const auto it = std::find_if(commands.begin(), commands.end(),
                    [&](const auto& cmd) { return cmd.uavId == b.id; });
                const auto& corner = engine.uavs[i].uav->routeCorner;
                const auto* arc = corner && corner->turn ? &*corner->turn : nullptr;
                csv << name << ',' << int(after.formation) << ',' << after.simTimeSec << ',' << dt << ','
                    << b.id << ',' << int(b.flightMode) << ',' << b.position.x << ',' << b.position.y << ','
                    << b.headingRad << ',' << b.speed << ',';
                if (it == commands.end()) csv << ",,,,";
                else csv << it->desiredVelocity.length() << ',' << it->desiredVelocity.x << ','
                         << it->desiredVelocity.y << ',' << it->avoidanceActive << ',';
                if (b.plannedPath.empty()) csv << ",,,";
                else {
                    const auto wp = b.plannedPath.front();
                    csv << wp.x << ',' << wp.y << ','
                        << (arc && arc->entered ? 0.0 : b.position.distanceTo(arc ? arc->entry : wp)) << ',';
                }
                csv << b.speed * b.speed / (2.0 * spec.maxAcceleration) << ',';
                if (arc) csv << arc->entry.x << ',' << arc->entry.y << ',' << arc->exit.x << ','
                             << arc->exit.y << ',' << arc->entered << ',';
                else csv << ",,,,,";
                csv << b.target.x << ',' << b.target.y << ',' << b.batteryPct << ',' << after.mapRevision
                    << ',' << (safety ? "safety" : limitExceeded ? "unexpected" : arrival ? "arrival" : "")
                    << ',' << std::quoted(b.emergencyReason.value_or(b.routeIssue.value_or(""))) << '\n';
            }
            if (limitExceeded && !safety) {
                std::cerr << name << " t=" << after.simTimeSec << " UAV " << b.id
                          << " speed " << a.speed << " -> " << b.speed << std::endl;
            }
            CORE_CHECK(!limitExceeded || safety);
            CORE_CHECK(b.speed >= 0 && b.speed <= spec.maxSpeed + 1e-6);
            CORE_CHECK(std::abs(std::remainder(b.headingRad - a.headingRad, 2.0 * std::acos(-1.0))) <=
                       spec.maxTurnRateRadPerSec * dt + 1e-6);
            CORE_CHECK(b.batteryPct >= 0 && b.batteryPct <= 100 && b.batteryPct <= a.batteryPct + 1e-6);
            CORE_CHECK(b.position.x >= 0 && b.position.x < scene.map.width &&
                       b.position.y >= 0 && b.position.y < scene.map.height);
            stops += arrival;
            safetyStops += safety;
            ++steps;
        }
    }
};

namespace {
constexpr double dt = 0.05;

// These missions have no timed events. Expose the command boundary between
// Navigation and Core so the exact input, including a missing command, is observable.
void runMission(CoreFlightProbe& probe, const std::string& name, FormationType formation) {
    const auto input = ScenarioLoader{}.loadFromFile(std::string(SCENARIO_DIR) + "/" + name + ".json");
    CORE_CHECK(input.ok());
    auto scene = *input.scenario;
    scene.formation = formation;
    NavigationService nav;
    nav.configureFromScenario(scene);
    SimulationEngine engine(scene, [&](const WorldSnapshot&, const UAVSnapshot& request) {
        return nav.planPath(request.position, request.target);
    });
    engine.start();
    for (int tick = 0; tick < 3600; ++tick) {
        engine.applyCommStatusUpdates(nav.analyzeConnections(engine.getSnapshot()));
        engine.applyRelayAssignments(nav.assignRelayTargets(engine.getSnapshot()));
        const auto before = engine.getSnapshot();
        const auto commands = nav.computeSteering(before, dt);
        engine.step(dt, commands);
        probe.checkStep(name, engine, scene, before, commands, dt);
        engine.applyCommStatusUpdates(nav.analyzeConnections(engine.getSnapshot()));
    }
}

void runClosure(CoreFlightProbe& probe, const std::string& name) {
    Scenario scene;
    scene.map = {800, 420, 10};
    UAVSpec spec;
    spec.id = 1;
    spec.maxSpeed = 32;
    spec.commRange = 1500;
    spec.position = {65, 205};
    spec.target = {735, 205};
    const bool rtl = name == "liveHome";
    scene.base = {rtl ? spec.target : spec.position, 1500};
    if (rtl) {
        spec.target = {410, 35};
        spec.batteryPct = 19;
    }
    scene.uavs.push_back(spec);
    SimulationEngine engine(scene, [&](const WorldSnapshot& world, const UAVSnapshot& uav) {
        if (world.mapRevision && name == "liveFront" && uav.flightMode != FlightMode::ReturningHome) {
            // A safe detour from rest does not make the incoming braking run safe.
            return PathResult{true, {uav.position, {uav.position.x, 90}, {735, 90}, uav.target}, {}};
        }
        if (world.mapRevision) return PathResult{false, {}, "Route closed"};
        return PathResult{true, {uav.position, uav.target}, {}};
    });
    engine.start();
    for (int tick = 0; tick < 80; ++tick) {
        const auto before = engine.getSnapshot();
        if (tick == 60) {
            const auto& uav = before.uavs.front();
            CORE_CHECK(std::abs(uav.speed - 32) < 1e-6);
            const Vec2 center = rtl ? scene.base.position :
                uav.position + Vec2{name == "liveFront" ? 84.0 : 0.0, 0.0};
            const ZoneSpec zone{name, ZoneShape::Circle, center, 0, 0, 80};
            CORE_CHECK(engine.zoneEditIssue(zone).has_value());
            CORE_CHECK(engine.getSnapshot().mapRevision == 0);
            engine.addNoFlyZone(zone);
        }
        engine.step(dt);
        probe.checkStep(name, engine, scene, before, {}, dt, tick == 60);
        if (tick == 60) {
            const auto stopped = engine.getSnapshot().uavs.front();
            CORE_CHECK(stopped.speed == 0.0 && stopped.position.distanceTo(before.uavs.front().position) == 0.0);
        }
    }
    const auto end = engine.getSnapshot().uavs.front();
    CORE_CHECK(!end.landedAtBase);
    if (name == "liveFront") {
        CORE_CHECK(end.speed > 0 && !end.routeIssue && end.position.y < 205);
    } else {
        CORE_CHECK(end.speed == 0);
        CORE_CHECK(rtl ? end.flightMode == FlightMode::Emergency : end.routeIssue.has_value());
    }
}
} // namespace

int main(int argc, char** argv) {
    CoreFlightProbe probe(argc > 1 ? argv[1] : nullptr);
    for (auto mode : {FormationType::None, FormationType::V, FormationType::Circle}) {
        runMission(probe, "demo", mode);
    }
    runMission(probe, "circle_patrol_relay", FormationType::Circle);
    for (const char* name : {"liveHere", "liveFront", "liveHome"}) runClosure(probe, name);
    CORE_CHECK(probe.safetyStops == 3 && probe.stops > 0);
    std::cout << probe.steps << " vehicle steps, " << probe.stops << " arrival stops, "
              << probe.safetyStops << " forced safety stops, 0 unexpected speed changes.\n";
}
