// A zone that only clips the start or goal cell must not make a free point
// unreachable. Geometry of the reported case: U3 beside obs_3.
#include "navigation/DynamicReplanner.h"
#include "navigation/NavigationRuntime.h"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void check(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

const Vec2 reported{731.75379561, 316.32257282};
const Vec2 goal{940.0, 480.0};

Scenario world() {
    Scenario s;
    s.map = {1200.0, 800.0, 20.0};
    s.base = {{100.0, 400.0}, 2000.0};
    s.obstacles.push_back({"obs_3", ZoneShape::Circle, {690.0, 340.0}, 0.0, 0.0, 48.0});
    return s;
}

double distanceToSegment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 d = b - a;
    const double squared = d.x * d.x + d.y * d.y;
    const double t = squared > 0.0
        ? std::fmax(0.0, std::fmin(1.0, ((p.x - a.x) * d.x + (p.y - a.y) * d.y) / squared)) : 0.0;
    return p.distanceTo(a + d * t);
}

void checkRoute(const Scenario& s, const PathResult& route, Vec2 start, Vec2 end) {
    check(route.success, "No route: " + route.reason);
    check(route.waypoints.front().distanceTo(start) < 1e-9, "Real start not preserved");
    check(route.waypoints.back().distanceTo(end) < 1e-9, "Real goal not preserved");
    for (std::size_t i = 1; i < route.waypoints.size(); ++i)
        for (const auto& zone : s.obstacles)
            check(distanceToSegment(zone.position, route.waypoints[i - 1],
                                    route.waypoints[i]) > zone.radius,
                  "Route segment cuts an obstacle");
}

void testPartlyBlockedEnds() {
    const Scenario s = world();
    const DynamicReplanner planner(s);
    checkRoute(s, planner.planPath(reported, goal), reported, goal);
    checkRoute(s, planner.planPath(goal, reported), goal, reported);
    // Tangent: a hair outside the circle still leaves the cell clipped.
    const Vec2 tangent{690.0 + 48.000001, 340.0};
    checkRoute(s, planner.planPath(tangent, goal), tangent, goal);
}

void testReasons() {
    Scenario s = world();
    const DynamicReplanner planner(s);
    const auto inside = planner.planPath({700.0, 340.0}, goal);
    check(!inside.success && inside.reason == "Start is inside obstacle obs_3", inside.reason);
    const auto edge = planner.planPath(goal, {738.0, 340.0});
    check(!edge.success && edge.reason == "Goal is inside obstacle obs_3", edge.reason);
    const auto outside = planner.planPath({-1.0, 10.0}, goal);
    check(!outside.success && outside.reason == "Start is outside the map", outside.reason);
    const auto rim = planner.planPath(reported, {1200.0, 10.0});
    check(!rim.success && rim.reason == "Goal is outside the map", rim.reason);

    // A free point walled in on every side: no link leads out.
    s.obstacles.clear();
    s.obstacles.push_back({"w1", ZoneShape::Rectangle, {385.0, 385.0}, 50.0, 8.0, 0.0});
    s.obstacles.push_back({"w2", ZoneShape::Rectangle, {385.0, 427.0}, 50.0, 8.0, 0.0});
    s.obstacles.push_back({"w3", ZoneShape::Rectangle, {385.0, 385.0}, 8.0, 50.0, 0.0});
    s.obstacles.push_back({"w4", ZoneShape::Rectangle, {427.0, 385.0}, 8.0, 50.0, 0.0});
    const DynamicReplanner boxed(s);
    check(!boxed.planPath({410.0, 410.0}, goal).success, "Left a closed box");
    check(!boxed.planPath(goal, {410.0, 410.0}).success, "Entered a closed box");
}

void testOldRevisionIgnored() {
    const Scenario s = world();
    DynamicReplanner planner(s);
    MapChange change;
    change.mapRevision = 1;
    check(planner.onMapChanged(change), "New revision refused");
    check(planner.planPath({700.0, 340.0}, goal).success, "Removed obstacle still blocks");
    change.mapRevision = 1;
    change.obstacles = s.obstacles;
    check(!planner.onMapChanged(change), "Old revision accepted");
    check(planner.planPath({700.0, 340.0}, goal).success, "Old revision changed the map");
}

void testRectangleAndNoFly() {
    Scenario s = world();
    s.obstacles.clear();
    s.noFlyZones.push_back({"nfz", ZoneShape::Rectangle, {600.0, 300.0}, 125.0, 80.0, 0.0});
    const DynamicReplanner planner(s);
    const Vec2 beside{726.0, 340.0};
    const auto route = planner.planPath(beside, goal);
    check(route.success, "No route from a cell clipped by a rectangle: " + route.reason);
    const auto inside = planner.planPath({700.0, 340.0}, goal);
    check(!inside.success && inside.reason == "Start is inside no-fly zone nfz", inside.reason);
}

// Core has to be able to fly the connection.
void testFlight() {
    Scenario s = world();
    UAVSpec uav;
    uav.id = 3;
    uav.type = UAVType::Recon;
    uav.position = reported;
    uav.target = goal;
    uav.maxSpeed = 30.0;
    uav.batteryPct = 100.0;
    uav.commRange = 2000.0;
    s.uavs.push_back(uav);
    NavigationRuntime runtime(s);
    runtime.start();
    for (int tick = 0; tick < 1200; ++tick) {
        runtime.step(0.05);
        const Vec2 at = runtime.getSnapshot().uavs.front().position;
        check(at.distanceTo({690.0, 340.0}) > 48.0, "Flew into the obstacle");
    }
    check(runtime.getSnapshot().uavs.front().flightMode == FlightMode::Completed,
          "Mission unfinished");
}

} // namespace

int main() {
    try {
        testPartlyBlockedEnds();
        testReasons();
        testOldRevisionIgnored();
        testRectangleAndNoFly();
        testFlight();
        std::cout << "Blocked cell route tests passed\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "Blocked cell route test failed: " << ex.what() << '\n';
        return 1;
    }
}
