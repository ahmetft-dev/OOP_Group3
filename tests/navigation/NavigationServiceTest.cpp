#include "navigation/NavigationService.h"

#include <cmath>
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

UAVSnapshot makeUav(int id, UAVType type, Vec2 position, double speed, double range) {
    UAVSnapshot uav;
    uav.id = id;
    uav.type = type;
    uav.position = position;
    uav.maxSpeed = speed;
    uav.commRange = range;
    uav.batteryPct = 90.0;
    return uav;
}

const SteeringCommand* findCommand(const std::vector<SteeringCommand>& commands, int id) {
    for (const auto& command : commands) {
        if (command.uavId == id) {
            return &command;
        }
    }

    return nullptr;
}

CommStatus findStatus(const std::vector<CommStatusUpdate>& updates, int id) {
    for (const auto& update : updates) {
        if (update.uavId == id) {
            return update.status;
        }
    }

    throw std::runtime_error("Communication update not found");
}

void testVFormationStableHeadingAndCornerSlew() {
    NavigationService navigation;
    WorldSnapshot world;
    world.running = true;
    world.formation = FormationType::V;
    world.map = {2000.0, 2000.0, 10.0};

    auto leader = makeUav(1, UAVType::Recon, {600.0, 600.0}, 20.0, 80.0);
    leader.flightMode = FlightMode::FollowingRoute;
    leader.velocity = {12.0, 0.0};
    leader.headingRad = 1.3; // Deliberately off-route, e.g. after avoidance.
    leader.target = {1200.0, 600.0};
    leader.plannedPath = {leader.target};
    world.uavs.push_back(leader);

    for (int id = 2; id <= 5; ++id) {
        const double rank = static_cast<double>(id / 2);
        const double side = id % 2 == 0 ? 1.0 : -1.0;
        auto follower = makeUav(id, UAVType::Cargo,
            {600.0 - 60.0 * rank, 600.0 + 60.0 * rank * side}, 20.0, 80.0);
        follower.flightMode = FlightMode::FollowingRoute;
        follower.velocity = {12.0, 0.0};
        follower.target = {1200.0, follower.position.y};
        follower.plannedPath = {follower.target};
        world.uavs.push_back(follower);
    }

    const auto baseline = navigation.computeSteering(world, 0.05);
    const SteeringCommand* stable = findCommand(baseline, 2);
    check(stable != nullptr && stable->desiredVelocity.distanceTo({12.0, 0.0}) < 1e-8,
          "V formation uses 60-unit slot spacing with no Boids drift");

    world.uavs.front().headingRad = -1.1;
    const auto disturbed = navigation.computeSteering(world, 0.05);
    const SteeringCommand* unchanged = findCommand(disturbed, 2);
    check(unchanged != nullptr && unchanged->desiredVelocity.distanceTo(stable->desiredVelocity) < 1e-8,
          "Transient leader heading does not rotate V formation");

    world.uavs.front().plannedPath = {{600.0, 1000.0}};
    world.uavs.front().target = {600.0, 1000.0};
    const auto enteringCorner = navigation.computeSteering(world, 0.05);
    const SteeringCommand* corner = findCommand(enteringCorner, 2);
    check(corner != nullptr &&
          corner->desiredVelocity.distanceTo(stable->desiredVelocity) > 0.01 &&
          corner->desiredVelocity.distanceTo(stable->desiredVelocity) < 4.0,
          "V formation target rotates gradually, not 90 degrees in one frame");

    // Switching off a formation discards the old axis before a later activation.
    world.formation = FormationType::None;
    navigation.computeSteering(world, 0.05);
    world.formation = FormationType::V;
    const auto reactivated = navigation.computeSteering(world, 0.05);
    const SteeringCommand* switched = findCommand(reactivated, 2);
    check(switched != nullptr &&
          switched->desiredVelocity.distanceTo(stable->desiredVelocity) > 4.0,
          "Reactivated formation begins with its current route, not stale orientation");
}

void testFormationLeaderRespectsSlowestMember() {
    NavigationService navigation;
    WorldSnapshot world;
    world.running = true;
    world.formation = FormationType::V;
    world.map = {2000.0, 2000.0, 10.0};
    auto leader = makeUav(1, UAVType::Recon, {600.0, 600.0}, 40.0, 100.0);
    leader.flightMode = FlightMode::FollowingRoute;
    leader.target = {1200.0, 600.0};
    leader.plannedPath = {leader.target};
    auto follower = makeUav(2, UAVType::Cargo, {540.0, 660.0}, 12.0, 100.0);
    follower.flightMode = FlightMode::FollowingRoute;
    follower.target = {1200.0, 660.0};
    follower.plannedPath = {follower.target};
    world.uavs = {leader, follower};
    const auto commands = navigation.computeSteering(world, 0.05);
    const auto* pace = findCommand(commands, 1);
    check(pace != nullptr, "Fast leader receives a formation pace command");
    check(pace->desiredVelocity.length() <= 12.0 + 1e-9,
          "Leader pace cannot exceed slowest eligible member max speed");
    check(pace->desiredVelocity.x > 0.0,
          "Leader keeps advancing along its route");
    world.formation = FormationType::None;
    check(findCommand(navigation.computeSteering(world, 0.05), 1) == nullptr,
          "Without formation the leader retains native route control");
}

void testCircleFormationStability() {
    NavigationService navigation;

    WorldSnapshot circle;
    circle.running = true;
    circle.formation = FormationType::Circle;
    circle.map = {2000.0, 2000.0, 10.0};

    auto leader = makeUav(1, UAVType::Recon, {600.0, 600.0}, 20.0, 80.0);
    leader.flightMode = FlightMode::FollowingRoute;
    leader.velocity = {10.0, 0.0};
    leader.headingRad = 0.0;
    leader.target = {1500.0, 600.0};
    leader.plannedPath = {leader.target};

    // For six aircraft and 70-unit spacing, the circle radius is 70.
    const double side = 70.0 * std::sqrt(3.0) / 2.0;
    auto follower = makeUav(2, UAVType::Cargo, {565.0, 600.0 + side}, 20.0, 80.0);
    follower.flightMode = FlightMode::FollowingRoute;
    follower.velocity = {10.0, 0.0};
    follower.target = {1500.0, 700.0};
    follower.plannedPath = {follower.target};

    circle.uavs = {leader, follower};
    const std::vector<Vec2> remotePositions = {
        {900.0, 300.0}, {900.0, 900.0}, {300.0, 300.0}, {300.0, 900.0}
    };
    int id = 3;
    for (const Vec2 position : remotePositions) {
        auto member = makeUav(id++, UAVType::Recon, position, 20.0, 80.0);
        member.flightMode = FlightMode::FollowingRoute;
        member.target = {1500.0, position.y};
        member.plannedPath = {member.target};
        circle.uavs.push_back(member);
    }

    const auto original = navigation.computeSteering(circle);
    const SteeringCommand* base = findCommand(original, 2);
    check(base != nullptr, "Circle follower receives steering");
    check(std::abs(base->desiredVelocity.y) < 2.0,
          "Six-UAV circle uses safe 70-unit spacing");
    check(findCommand(original, 1) == nullptr,
          "Leader stays on route when formation members are separated");

    WorldSnapshot turned = circle;
    turned.uavs.front().headingRad = 1.2;
    const auto rotated = navigation.computeSteering(turned);
    const SteeringCommand* afterTurn = findCommand(rotated, 2);
    check(afterTurn != nullptr &&
          base->desiredVelocity.distanceTo(afterTurn->desiredVelocity) < 1e-9,
          "Circle slots do not rotate with a transient leader heading");
    check(turned.uavs.front().headingRad == 1.2,
          "Steering does not modify the input world snapshot");

    turned.uavs.front().plannedPath.insert(
        turned.uavs.front().plannedPath.begin(), turned.uavs.front().position);
    const auto withCoincidentWaypoint = navigation.computeSteering(turned);
    const SteeringCommand* afterWaypoint = findCommand(withCoincidentWaypoint, 2);
    check(afterWaypoint != nullptr &&
          base->desiredVelocity.distanceTo(afterWaypoint->desiredVelocity) < 1e-9,
          "Circle skips a waypoint coincident with the leader");

    // A genuinely unsafe neighbor must still trigger leader collision avoidance.
    circle.uavs[1].position = {610.0, 600.0};
    const auto close = navigation.computeSteering(circle);
    const SteeringCommand* leaderAvoidance = findCommand(close, 1);
    check(leaderAvoidance != nullptr && leaderAvoidance->avoidanceActive,
          "Leader collision avoidance remains enabled for real hazards");
}


void testIndependentMissionsDoNotBecomePermanentFormationSlots() {
    Scenario scenario;
    scenario.map = {500.0, 500.0, 10.0};
    scenario.base.position = {20.0, 20.0};
    scenario.formation = FormationType::Circle;

    UAVSpec leadSpec;
    leadSpec.id = 1;
    leadSpec.type = UAVType::Recon;
    leadSpec.position = {150.0, 150.0};
    leadSpec.target = {450.0, 150.0};
    leadSpec.maxSpeed = 20.0;
    leadSpec.commRange = 80.0;

    UAVSpec followerSpec;
    followerSpec.id = 2;
    followerSpec.type = UAVType::Cargo;
    followerSpec.position = {80.0, 150.0};
    followerSpec.target = {50.0, 450.0};
    followerSpec.maxSpeed = 20.0;
    followerSpec.commRange = 80.0;
    scenario.uavs = {leadSpec, followerSpec};

    NavigationService navigation;
    navigation.configureFromScenario(scenario);

    WorldSnapshot world;
    world.running = true;
    world.map = scenario.map;
    world.formation = FormationType::Circle;
    auto lead = makeUav(1, UAVType::Recon, leadSpec.position, 20.0, 80.0);
    lead.flightMode = FlightMode::FollowingRoute;
    lead.target = leadSpec.target;
    lead.plannedPath = {lead.target};
    auto follower = makeUav(2, UAVType::Cargo, followerSpec.position, 20.0, 80.0);
    follower.flightMode = FlightMode::FollowingRoute;
    follower.target = followerSpec.target;
    follower.plannedPath = {follower.target};
    world.uavs = {lead, follower};

    const auto independent = navigation.computeSteering(world, 0.05);
    check(findCommand(independent, 1) == nullptr &&
          findCommand(independent, 2) == nullptr,
          "Incompatible mission goals preserve individual A* route control");

    // Compatible endpoints must still allow genuine circle formation.
    world.uavs[1].target = {445.0, 160.0};
    world.uavs[1].plannedPath = {world.uavs[1].target};
    const auto compatible = navigation.computeSteering(world, 0.05);
    check(findCommand(compatible, 2) != nullptr,
          "Compatible missions still receive circle slot tracking");
}

void testSharedCircleGroupsRelayAndReleases() {
    Scenario scenario;
    scenario.map = {1400.0, 1300.0, 10.0};
    scenario.base.position = {50.0, 50.0};
    scenario.formation = FormationType::Circle;
    NavigationService navigation;
    navigation.configureFromScenario(scenario);

    WorldSnapshot world;
    world.running = true;
    world.map = scenario.map;
    world.formation = FormationType::Circle;
    constexpr double pi = 3.14159265358979323846;
    const double radius = 70.0 / (2.0 * std::sin(pi / 5.0));
    const Vec2 center{400.0 - radius, 400.0};
    for (int id = 1; id <= 5; ++id) {
        const double angle = 2.0 * pi * static_cast<double>(id - 1) / 5.0;
        auto uav = makeUav(id, UAVType::Recon,
            {center.x + radius * std::cos(angle), center.y + radius * std::sin(angle)},
            22.0, 300.0);
        uav.flightMode = FlightMode::FollowingRoute;
        uav.target = {1050.0, 400.0};
        uav.plannedPath = {uav.target};
        world.uavs.push_back(uav);
    }
    auto assignedRelay = makeUav(6, UAVType::Relay, {350.0, 600.0}, 20.0, 300.0);
    assignedRelay.flightMode = FlightMode::FollowingRoute;
    assignedRelay.target = {1200.0, 1200.0};
    assignedRelay.plannedPath = {assignedRelay.target};
    assignedRelay.relayAssignedUavId = 77;
    world.uavs.push_back(assignedRelay);

    const auto east = navigation.computeSteering(world, 0.05);
    const auto active = navigation.lastFormationStatus();
    check(active.selected == FormationType::Circle &&
          active.applied == FormationType::Circle && active.members.size() == 5,
          "Shared-leg 5-UAV Circle is active despite far-away assigned Relay target");
    check(findCommand(east, 2) != nullptr &&
          findCommand(east, 3) != nullptr &&
          findCommand(east, 4) != nullptr &&
          findCommand(east, 5) != nullptr,
          "Circle follower commands are actually emitted");
    check(std::find(active.members.begin(), active.members.end(), 6) == active.members.end(),
          "Assigned Relay is excluded from Circle group");

    for (int id = 1; id <= 5; ++id) {
        world.uavs[static_cast<std::size_t>(id - 1)].target = {720.0, 1100.0};
        world.uavs[static_cast<std::size_t>(id - 1)].plannedPath = {{720.0, 1100.0}};
    }
    const auto north = navigation.computeSteering(world, 0.05);
    check(navigation.lastFormationStatus().applied == FormationType::Circle &&
          findCommand(north, 2) != nullptr,
          "Circle survives a shared 90-degree turn");

    const Vec2 destinations[5] = {
        {1150.0, 990.0}, {1010.0, 1100.0}, {850.0, 1100.0},
        {630.0, 1130.0}, {500.0, 990.0}
    };
    for (int id = 1; id <= 5; ++id) {
        auto& member = world.uavs[static_cast<std::size_t>(id - 1)];
        member.target = destinations[id - 1];
        member.plannedPath = {member.target};
    }
    navigation.computeSteering(world, 0.05);
    const auto released = navigation.lastFormationStatus();
    check(released.selected == FormationType::Circle &&
          released.applied == FormationType::None && released.members.empty(),
          "Followers release to their individual missions after shared leg");
    check(!released.reason.empty(), "Navigation publishes inactive-formation reason");
}

void testOverlappingCorridorsWithDistinctDestinations() {
    Scenario scenario;
    scenario.map = {1500.0, 1400.0, 10.0};
    scenario.base.position = {50.0, 50.0};
    scenario.formation = FormationType::Circle;
    NavigationService navigation;
    navigation.configureFromScenario(scenario);

    WorldSnapshot world;
    world.running = true;
    world.map = scenario.map;
    world.formation = FormationType::Circle;

    auto a = makeUav(1, UAVType::Recon, {450.0, 500.0}, 22.0, 500.0);
    a.flightMode = FlightMode::FollowingRoute;
    a.target = {1300.0, 1100.0};
    a.plannedPath = {a.position, {850.0, 500.0}, {850.0, 1050.0}, a.target};
    a.velocity = {12.0, 0.0};
    auto b = makeUav(2, UAVType::Cargo, {380.0, 500.0}, 22.0, 500.0);
    b.flightMode = FlightMode::FollowingRoute;
    b.target = {1250.0, 150.0};
    b.plannedPath = {b.position, {780.0, 500.0}, {780.0, 180.0}, b.target};
    b.velocity = {12.0, 0.0};

    auto relay = makeUav(3, UAVType::Relay, {400.0, 750.0}, 22.0, 500.0);
    relay.flightMode = FlightMode::FollowingRoute;
    relay.target = {850.0, 520.0};
    relay.plannedPath = {relay.target};
    relay.relayAssignedUavId = 99;
    world.uavs = {a, b, relay};

    const auto together = navigation.computeSteering(world, 0.05);
    const auto status = navigation.lastFormationStatus();
    check(status.applied == FormationType::Circle && status.members.size() == 2 &&
          findCommand(together, 2) != nullptr,
          "Parallel shared corridor groups aircraft with distinct final goals");
    check(std::find(status.members.begin(), status.members.end(), 3) == status.members.end(),
          "Active communications Relay does not join or break corridor group");

    // A shared eastbound corridor ends as each aircraft takes a different turn.
    world.uavs[0].position = {820.0, 500.0};
    world.uavs[0].plannedPath = {world.uavs[0].position, {840.0, 500.0},
                                  {840.0, 1000.0}, world.uavs[0].target};
    world.uavs[1].position = {750.0, 500.0};
    world.uavs[1].plannedPath = {world.uavs[1].position, {770.0, 500.0},
                                  {770.0, 180.0}, world.uavs[1].target};
    navigation.computeSteering(world, 0.05);
    const auto separated = navigation.lastFormationStatus();
    check(separated.applied == FormationType::None && separated.members.empty(),
          "Divergent turns release the shared corridor before an incorrect formation chase");

    // Similar initial heading alone is not sufficient; the routes must agree
    // for the entire lookahead corridor.
    world.uavs[0].position = a.position;
    world.uavs[0].plannedPath = {a.position, {500.0, 500.0},
                                  {500.0, 850.0}, a.target};
    world.uavs[1].position = b.position;
    world.uavs[1].plannedPath = {b.position, {430.0, 500.0},
                                  {430.0, 180.0}, b.target};
    navigation.computeSteering(world, 0.05);
    check(navigation.lastFormationStatus().applied == FormationType::None,
          "A common 50-unit prefix is too short to force a formation");

    // Two unrelated distant objectives might produce nearly parallel rays.
    // Do not silently recreate a Circle after their shared-leg release.
    world.uavs[0].position = {450.0, 500.0};
    world.uavs[1].position = {380.0, 500.0};
    world.uavs[0].target = {1300.0, 900.0};
    world.uavs[1].target = {1250.0, 850.0};
    world.uavs[0].plannedPath = {world.uavs[0].target};
    world.uavs[1].plannedPath = {world.uavs[1].target};
    navigation.computeSteering(world, 0.05);
    check(navigation.lastFormationStatus().applied == FormationType::None,
          "Direct-to-goal bearings cannot re-form already-independent missions");
}

void testMissionSplitCannotReassembleOnParallelAStarSegments() {
    Scenario scenario;
    scenario.map = {1500.0, 1400.0, 10.0};
    scenario.base.position = {50.0, 50.0};
    scenario.formation = FormationType::Circle;
    NavigationService navigation;
    navigation.configureFromScenario(scenario);

    WorldSnapshot world;
    world.running = true;
    world.map = scenario.map;
    world.formation = FormationType::Circle;
    auto lead = makeUav(1, UAVType::Recon, {500.0, 500.0}, 22.0, 500.0);
    lead.flightMode = FlightMode::FollowingRoute;
    lead.target = {1000.0, 500.0};
    lead.plannedPath = {lead.target};
    lead.velocity = {12.0, 0.0};
    auto follower = makeUav(2, UAVType::Cargo, {430.0, 500.0}, 22.0, 500.0);
    follower.flightMode = FlightMode::FollowingRoute;
    follower.target = lead.target;
    follower.plannedPath = {follower.target};
    follower.velocity = {12.0, 0.0};
    world.uavs = {lead, follower};
    navigation.computeSteering(world, 0.05);
    check(navigation.lastFormationStatus().applied == FormationType::Circle,
          "Common mission has an active Circle before the split");

    // Distinct destinations can still generate long matched first A* legs.
    // Geometry alone must not countermand the explicit mission split.
    world.uavs[0].target = {1300.0, 1100.0};
    world.uavs[0].plannedPath = {world.uavs[0].position, {900.0, 500.0},
                                  {900.0, 1050.0}, world.uavs[0].target};
    world.uavs[1].target = {1250.0, 150.0};
    world.uavs[1].plannedPath = {world.uavs[1].position, {830.0, 500.0},
                                  {830.0, 180.0}, world.uavs[1].target};
    navigation.computeSteering(world, 0.05);
    check(navigation.lastFormationStatus().applied == FormationType::None,
          "Split missions take precedence over an overlapping A* corridor");
    navigation.computeSteering(world, 0.05);
    check(navigation.lastFormationStatus().applied == FormationType::None &&
          navigation.lastFormationStatus().reason.find("independent") != std::string::npos,
          "Released missions remain independent in later frames");

    // An explicit formation mode cycle is an intentional user re-arm.
    world.formation = FormationType::None;
    navigation.computeSteering(world, 0.05);
    world.formation = FormationType::Circle;
    navigation.computeSteering(world, 0.05);
    check(navigation.lastFormationStatus().applied == FormationType::Circle,
          "Explicit formation mode re-selection permits a new shared corridor");
}

int main() {
    try {
        NavigationService navigation;

        bool rejected = false;

        try {
            navigation.planPath({20.0, 20.0}, {100.0, 20.0});
        } catch (const std::logic_error&) {
            rejected = true;
        }

        check(rejected, "Unconfigured path planning rejected");

        Scenario scenario;
        scenario.map = {300.0, 200.0, 10.0};
        scenario.base.position = {10.0, 60.0};
        scenario.base.commRange = 75.0;

        navigation.configureFromScenario(scenario);

        // A 15-unit relay hop must not zig-zag through grid centres.
        // This exercises the routing clear path that previously stalled the relay.
        const auto shortHop = navigation.planPath({50.0, 60.0}, {65.0, 60.0});
        check(shortHop.success && shortHop.waypoints.size() == 2 &&
              shortHop.waypoints.front().distanceTo({50.0, 60.0}) < 1e-9 &&
              shortHop.waypoints.back().distanceTo({65.0, 60.0}) < 1e-9,
              "routing clear path uses a direct short hop");

        const Vec2 start{20.0, 20.0};
        const Vec2 goal{100.0, 20.0};

        const auto path = navigation.planPath(start, goal);

        check(path.success, "Initial path succeeds");
        check(!path.waypoints.empty(), "Path has waypoints");
        check(path.waypoints.front().distanceTo(start) < 1e-9, "Path includes start");
        check(path.waypoints.back().distanceTo(goal) < 1e-9, "Path includes goal");
        check(path.waypoints.size() == 4 &&
              path.waypoints[1].distanceTo({25.0, 25.0}) == 0.0 &&
              path.waypoints[2].distanceTo({105.0, 25.0}) == 0.0,
              "Straight runs are compacted while turns at off-center endpoints are preserved");

        const auto horizontal = navigation.planPath({25.0, 25.0}, {105.0, 25.0});
        check(horizontal.success && horizontal.waypoints.size() == 2,
              "A straight horizontal route contains only its endpoints");
        const auto diagonal = navigation.planPath({25.0, 25.0}, {105.0, 105.0});
        check(diagonal.success && diagonal.waypoints.size() == 2,
              "A straight diagonal route contains only its endpoints");

        const auto reverses = navigation.planPath({25.0, 25.0}, {101.0, 25.0});
        check(reverses.success && reverses.waypoints.size() == 3 &&
              reverses.waypoints[1].distanceTo({105.0, 25.0}) == 0.0,
              "A reversal is preserved even on the same line");

        ZoneSpec blockedGoal;
        blockedGoal.id = "blocked-goal";
        blockedGoal.shape = ZoneShape::Rectangle;
        blockedGoal.position = {95.0, 15.0};
        blockedGoal.width = 20.0;
        blockedGoal.height = 20.0;

        MapChange change;
        change.mapRevision = 1;
        change.noFlyZones.push_back(blockedGoal);

        navigation.onMapChanged(change);

        check(!navigation.planPath(start, goal).success, "Map change blocks destination");

        change.noFlyZones.clear();
        navigation.onMapChanged(change);

        check(!navigation.planPath(start, goal).success, "Outdated map revision ignored");

        navigation.configureFromScenario(scenario);

        check(navigation.planPath(start, goal).success, "Reconfiguration restores map");

        WorldSnapshot network;
        network.map = scenario.map;
        network.base = scenario.base;

        network.uavs = {
            makeUav(1, UAVType::Relay, {50.0, 60.0}, 20.0, 85.0),
            makeUav(2, UAVType::Recon, {150.0, 60.0}, 20.0, 85.0),
            makeUav(3, UAVType::Cargo, {25.0, 60.0}, 20.0, 40.0)
        };

        const auto connections = navigation.analyzeConnections(network);

        check(connections.size() == 3, "Communication results for all UAVs");
        check(findStatus(connections, 1) == CommStatus::Connected, "Relay directly connected");
        check(findStatus(connections, 2) == CommStatus::Disconnected, "Remote UAV disconnected");
        check(findStatus(connections, 3) == CommStatus::Connected, "Nearby UAV connected");

        const auto assignments = navigation.assignRelayTargets(network);

        check(assignments.size() == 1, "RelayCoordinator creates assignment");
        check(assignments[0].relayUavId == 1, "Correct relay assigned");
        check(assignments[0].assignedUavId.has_value(), "Assignment has UAV ID");
        check(*assignments[0].assignedUavId == 2, "Correct disconnected UAV");
        check(assignments[0].target.has_value(), "Assignment has target");

        WorldSnapshot predicted = network;
        predicted.uavs[0].position = *assignments[0].target;

        const auto restored = navigation.analyzeConnections(predicted);

        check(findStatus(restored, 2) == CommStatus::Relayed, "Relay restores connection");
        check(findStatus(restored, 3) == CommStatus::Connected, "Existing connection preserved");

        WorldSnapshot flight;
        flight.running = true;
        flight.map = scenario.map;

        auto first = makeUav(10, UAVType::Recon, {20.0, 20.0}, 10.0, 40.0);
        first.flightMode = FlightMode::FollowingRoute;
        first.plannedPath = {{170.0, 20.0}};

        flight.uavs = {first};

        check(navigation.computeSteering(flight).empty(), "Normal A* flight not overridden");

        auto second = makeUav(11, UAVType::Cargo, {35.0, 20.0}, 10.0, 40.0);
        second.flightMode = FlightMode::Idle;

        flight.uavs.push_back(second);

        const auto avoidance = navigation.computeSteering(flight);
        const SteeringCommand* avoidCommand = findCommand(avoidance, 10);

        check(avoidCommand != nullptr, "Collision avoidance command generated");
        check(avoidCommand->avoidanceActive, "Collision avoidance marked active");
        check(avoidCommand->desiredVelocity.length() <= 10.0 + 1e-9, "Speed limit respected");

        flight.uavs[0].batteryPct = 15.0;

        check(navigation.computeSteering(flight).empty(), "Low-battery flight remains with Core");

        WorldSnapshot formation;
        formation.running = true;
        formation.map = scenario.map;
        formation.formation = FormationType::V;

        auto leader = makeUav(1, UAVType::Recon, {100.0, 100.0}, 20.0, 80.0);
        leader.flightMode = FlightMode::FollowingRoute;
        leader.headingRad = 0.0;
        leader.velocity = {5.0, 0.0};
        leader.plannedPath = {{170.0, 100.0}};

        auto follower = makeUav(2, UAVType::Cargo, {150.0, 150.0}, 20.0, 80.0);
        follower.flightMode = FlightMode::FollowingRoute;
        follower.plannedPath = {{170.0, 150.0}};

        formation.uavs = {leader, follower};

        const auto steering = navigation.computeSteering(formation);

        check(findCommand(steering, 1) == nullptr, "Leader keeps native route following");

        const SteeringCommand* followerCommand = findCommand(steering, 2);

        check(followerCommand != nullptr, "Follower receives formation steering");
        check(followerCommand->desiredVelocity.x < 0.0, "Follower moves toward V formation slot");
        check(followerCommand->desiredVelocity.length() <= 20.0 + 1e-9, "Formation speed bounded");

        ZoneSpec barrier;
        barrier.id = "barrier";
        barrier.shape = ZoneShape::Rectangle;
        barrier.position = {110.0, 90.0};
        barrier.width = 20.0;
        barrier.height = 100.0;

        formation.noFlyZones.push_back(barrier);

        const auto blockedFormation = navigation.computeSteering(formation);

        check(findCommand(blockedFormation, 2) == nullptr, "Blocked formation movement falls back to route");

        formation.noFlyZones.clear();
        formation.uavs[1].flightMode = FlightMode::ReturningHome;

        check(findCommand(navigation.computeSteering(formation), 2) == nullptr, "Returning UAV not overridden");

        formation.running = false;

        check(navigation.computeSteering(formation).empty(), "Paused simulation has no steering");

        testFormationLeaderRespectsSlowestMember();
        testCircleFormationStability();
        testIndependentMissionsDoNotBecomePermanentFormationSlots();
        testSharedCircleGroupsRelayAndReleases();
        testOverlappingCorridorsWithDistinctDestinations();
        testMissionSplitCannotReassembleOnParallelAStarSegments();
        testVFormationStableHeadingAndCornerSlew();

        std::cout << "NavigationService tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr << "NavigationService test failed: " << ex.what() << '\n';
        return 1;
    }
}
