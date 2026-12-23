#include "navigation/NavigationRuntime.h"
#include "io/ScenarioLoader.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double dt = 0.05;

void require(bool ok, const char* why) {
    if (!ok) throw std::runtime_error(why);
}

const UAVSnapshot& byId(const WorldSnapshot& s, int id) {
    for (const auto& u : s.uavs) if (u.id == id) return u;
    throw std::runtime_error("Missing UAV");
}

Scenario makeScenario() {
    ScenarioLoader loader;
    const auto loaded = loader.loadFromFile(AEROGRID_CIRCLE_SCENARIO_PATH);
    if (!loaded.ok()) {
        std::string reason = "JSON Circle scenario failed to load";
        for (const auto& error : loaded.errors) reason += " | " + error;
        throw std::runtime_error(reason);
    }
    require(loaded.scenario->formation == FormationType::Circle,
            "JSON Circle scenario unexpectedly selects a different formation");
    require(loaded.scenario->uavs.size() == 5,
            "JSON Circle acceptance requires exactly five UAVs");
    for (int i = 0; i < 5; ++i) {
        const auto& uav = loaded.scenario->uavs[static_cast<std::size_t>(i)];
        require(uav.id == i + 1 && uav.type == UAVType::Recon,
                "JSON UAV IDs/types are not in the expected order");
    }
    return *loaded.scenario;
}

struct Result {
    double minDistance = std::numeric_limits<double>::infinity();
    double minTime = 0.0;
    int minA = 0;
    int minB = 0;
    int circleTicks = 0;
    int circleEastTicks = 0;
    int circleNorthTicks = 0;
    int releasedTicks = 0;
    int postReleaseCircleTicks = 0;
    std::string releaseReason;
    int completed = 0;
    double turnDegrees = 0.0;
    std::array<double, 5> firstGoalTime{};
};

Result execute(const std::string& csvPath) {
    auto scenario = makeScenario();
    NavigationRuntime runtime(scenario);
    runtime.start();
    std::ofstream csv;
    if (!csvPath.empty()) {
        csv.open(csvPath);
        require(csv.good(), "Cannot open acceptance telemetry CSV");
        csv << "time,id,x,y,speed,heading,mode,selected,applied,phase,target_x,target_y\n";
        csv << std::fixed << std::setprecision(6);
    }
    Result r;
    r.firstGoalTime.fill(-1.0);
    const std::array<Vec2, 5> individualGoals{{
        {1150.0, 990.0}, {1010.0, 1100.0}, {850.0, 1100.0},
        {630.0, 1130.0}, {500.0, 990.0}
    }};
    int phase = 0;
    double headingBeforeTurn = 0.0;
    double headingAfterTurn = 0.0;
    for (int tick = 0; tick < 3600; ++tick) {
        const auto before = runtime.getSnapshot();
        const auto& leader = byId(before, 1);
        if (phase == 0 && leader.position.x >= 680.0) {
            headingBeforeTurn = leader.headingRad;
            for (int id = 1; id <= 5; ++id)
                runtime.setTarget(id, {720.0, 1100.0});
            phase = 1;
        }
        if (phase == 1 && leader.position.y >= 755.0) {
            headingAfterTurn = leader.headingRad;
            for (int id = 1; id <= 5; ++id)
                runtime.setTarget(id, individualGoals[static_cast<std::size_t>(id - 1)]);
            phase = 2;
        }
        runtime.step(dt);
        const auto world = runtime.getSnapshot();
        const auto status = runtime.formationStatus();
        if (status.applied == FormationType::Circle && status.members.size() >= 4) {
            ++r.circleTicks;
            if (phase == 0) ++r.circleEastTicks;
            if (phase == 1) ++r.circleNorthTicks;
        }
        if (phase == 2 && status.selected == FormationType::Circle &&
            status.applied == FormationType::None) ++r.releasedTicks;
        if (phase == 2 && status.applied == FormationType::Circle)
            ++r.postReleaseCircleTicks;
        if (phase == 2 && status.applied == FormationType::None &&
            r.releaseReason.empty() && !status.reason.empty())
            r.releaseReason = status.reason;
        for (std::size_t i = 0; i < world.uavs.size(); ++i) {
            const auto& a = world.uavs[i];
            if (csv.good()) csv << world.simTimeSec << ',' << a.id << ','
                << a.position.x << ',' << a.position.y << ',' << a.speed << ','
                << a.headingRad << ',' << static_cast<int>(a.flightMode) << ','
                << static_cast<int>(status.selected) << ','
                << static_cast<int>(status.applied) << ',' << phase << ','
                << a.target.x << ',' << a.target.y << '\n';
            if (phase == 2 && r.firstGoalTime[i] < 0.0 &&
                a.position.distanceTo(individualGoals[i]) <= 1.0 &&
                a.flightMode == FlightMode::Completed)
                r.firstGoalTime[i] = world.simTimeSec;
            for (std::size_t j = i + 1; j < world.uavs.size(); ++j) {
                const auto& b = world.uavs[j];
                const double dist = a.position.distanceTo(b.position);
                if (dist < r.minDistance) {
                    r.minDistance = dist;
                    r.minTime = world.simTimeSec;
                    r.minA = a.id;
                    r.minB = b.id;
                }
            }
        }
    }
    const auto final = runtime.getSnapshot();
    for (const auto& uav : final.uavs) {
        if (uav.flightMode == FlightMode::Completed) ++r.completed;
    }
    r.turnDegrees = std::abs(std::remainder(headingAfterTurn - headingBeforeTurn, 2.0 * pi)) * 180.0 / pi;
    return r;
}
} // namespace

int main(int argc, char** argv) {
    try {
        std::string csvPath;
        if (argc == 3 && std::string(argv[1]) == "--csv") csvPath = argv[2];
        const Result r = execute(csvPath);
        std::cout << std::fixed << std::setprecision(3)
                  << "SHARED CIRCLE ACCEPTANCE\n"
                  << "minDistance=" << r.minDistance << " pair=" << r.minA << '-' << r.minB
                  << " at=" << r.minTime << "s\n"
                  << "circleTicks=" << r.circleTicks
                  << " eastTicks=" << r.circleEastTicks
                  << " northTicks=" << r.circleNorthTicks
                  << " releasedTicks=" << r.releasedTicks
                  << " postReleaseCircleTicks=" << r.postReleaseCircleTicks << "\n"
                  << "releaseReason=" << r.releaseReason << "\n"
                  << "leaderTurnDegrees=" << r.turnDegrees << "\n"
                  << "completed=" << r.completed << "/5\n";
        for (std::size_t i = 0; i < r.firstGoalTime.size(); ++i)
            std::cout << "UAV " << i + 1 << " goalTime=" << r.firstGoalTime[i] << "s\n";
        require(r.minDistance >= 20.0, "Collision separation below 20 units");
        require(r.circleEastTicks >= 20, "No genuine eastbound five-member Circle steering");
        require(r.circleNorthTicks >= 20, "Circle not active through the corner");
        require(r.turnDegrees >= 60.0, "Leader did not execute the expected 90-degree turn");
        require(r.releasedTicks >= 20, "Circle was not released for independent missions");
        require(!r.releaseReason.empty(), "Navigation did not publish a Circle release reason");
        require(r.postReleaseCircleTicks == 0,
                "Circle reactivated after divergent individual missions were assigned");
        require(r.completed == 5, "Not all five missions reached Completed");
        for (const double t : r.firstGoalTime) require(t >= 0.0, "Individual mission goal was not reached");
        std::cout << "PASS: 5/5, active Circle, 90-degree turn, safe release\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
