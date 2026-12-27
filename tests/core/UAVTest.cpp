#include "core/FlightBehavior.h"
#include "core/UAV.h"
#include "io/Scenario.h"
#include "navigation/NavigationTypes.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace {

static_assert(std::is_abstract_v<UAV>);
static_assert(std::is_abstract_v<FlightBehavior>);

constexpr double pi = 3.14159265358979323846;
constexpr double degreesToRadians = pi / 180.0;

class TestUAV final : public UAV {
public:
    explicit TestUAV(const UAVSpec& spec) : UAV(spec, 100.0) {}

    UAVType getType() const noexcept override {
        return UAVType::Cargo;
    }

    using UAV::consumeEnergyWh;
};

UAVSpec exampleSpec() {
    UAVSpec spec;
    spec.id = 7;
    spec.type = UAVType::Cargo;
    spec.position = {10.0, 20.0};
    spec.maxSpeed = 10.0;
    spec.batteryPct = 80.0;
    spec.commRange = 120.0;
    spec.target = {50.0, 40.0};
    return spec;
}

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool near(double a, double b) {
    return std::abs(a - b) < 1e-9;
}

template <typename Operation>
void expectInvalidArgument(Operation operation) {
    try {
        operation();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Expected std::invalid_argument.");
}

void testMovementAndSnapshot() {
    TestUAV uav(exampleSpec());
    const UAVSnapshot initial = uav.getSnapshot();
    check(initial.id == 7 && initial.type == UAVType::Cargo,
          "Snapshot should use the entity ID and derived UAV type.");
    check(near(initial.batteryPct, 80.0) && near(initial.commRange, 120.0),
          "Snapshot should expose the initial battery charge and radio range.");
    check(near(initial.target.x, 50.0) && near(initial.target.y, 40.0),
          "Snapshot should expose the initial target.");

    uav.setPlannedPath({initial.target});
    uav.setVelocity({12.0, 16.0});
    SimEntity& entity = uav;
    entity.update(0.5);
    uav.consumeEnergyWh(5.0);
    uav.setCommStatus(CommStatus::Relayed);

    const UAVSnapshot moving = uav.getSnapshot();
    check(near(moving.velocity.x, 6.0) && near(moving.velocity.y, 8.0) &&
          near(moving.speed, moving.maxSpeed), "Speed should be capped without changing direction.");
    check(near(moving.position.x, 13.0) && near(moving.position.y, 24.0),
          "Update should advance position by velocity times the time step.");
    check(near(moving.headingRad, std::atan2(8.0, 6.0)), "Heading should follow the movement direction.");
    const Vec2 gpsPosition = uav.getGpsPosition();
    check(near(gpsPosition.x, moving.position.x) && near(gpsPosition.y, moving.position.y),
          "GPS should report the updated simulation position.");
    check(near(moving.batteryPct, 75.0), "Snapshot should reflect energy consumed by the UAV.");
    check(moving.flightMode == FlightMode::FollowingRoute && moving.commStatus == CommStatus::Relayed,
          "Flight mode and communication status should be independent.");

    uav.setVelocity({});
    const UAVSnapshot stopped = uav.getSnapshot();
    check(near(stopped.speed, 0.0) && near(stopped.headingRad, moving.headingRad),
          "A stopped UAV should retain its last heading.");
}

void testShortestTurnAcrossPi() {
    const auto direction = [](double heading) { return Vec2{std::cos(heading), std::sin(heading)}; };
    const auto clearSegment = [](Vec2, Vec2) { return true; };
    constexpr double step = 0.25;
    for (const double sign : {1.0, -1.0}) {
        const double initialHeading = sign * 179.0 * degreesToRadians;
        const double desiredHeading = -sign * 176.0 * degreesToRadians;
        const double expectedHeading = -sign * 179.0 * degreesToRadians;
        UAVSpec spec = exampleSpec();
        spec.maxTurnRateRadPerSec = 8.0 * degreesToRadians;
        const Vec2 waypoint = spec.position + direction(desiredHeading) * 5.0;

        TestUAV following(spec);
        following.setVelocity(direction(initialHeading));
        following.setPlannedPath({waypoint});
        following.updateAlongPath(step, clearSegment);
        const double turningTime = step - 1.0 / spec.maxAcceleration;
        const double expectedRouteHeading = std::remainder(
            initialHeading + sign * spec.maxTurnRateRadPerSec * turningTime, 2.0 * pi);
        check(near(following.getSnapshot().headingRad, expectedRouteHeading),
              "A moving UAV should brake before crossing the angular seam by the shorter limited turn.");

        TestUAV steered(spec);
        steered.setVelocity(direction(initialHeading));
        steered.updateWithSteering(step, direction(desiredHeading), false, clearSegment);
        check(near(steered.getSnapshot().headingRad, expectedHeading),
              "Steering should cross the angular seam by the shorter limited turn.");
    }
}

void testSteeringAcceleratesAndBrakes() {
    UAVSpec spec = exampleSpec();
    spec.maxAcceleration = 4.0;
    TestUAV uav(spec);
    const auto clearSegment = [](Vec2, Vec2) { return true; };

    uav.updateWithSteering(0.25, {spec.maxSpeed, 0.0}, false, clearSegment);
    const UAVSnapshot accelerating = uav.getSnapshot();
    check(near(accelerating.speed, 1.0) && near(accelerating.position.x, spec.position.x + 0.125),
          "Steering should integrate motion while accelerating to the per-step speed limit.");

    uav.updateWithSteering(0.5, {}, false, clearSegment);
    const UAVSnapshot stopped = uav.getSnapshot();
    check(near(stopped.speed, 0.0) && near(stopped.position.x, spec.position.x + 0.25),
          "Steering should brake to a stop and stay in place for the rest of the step.");
}

void testAccelerationAndWaypointArrival() {
    UAVSpec spec = exampleSpec();
    spec.maxAcceleration = 4.0;
    const Vec2 waypoint{spec.position.x + 1.5, spec.position.y};
    const auto clearSegment = [](Vec2, Vec2) { return true; };
    constexpr double step = 0.05;
    constexpr double tolerance = 1e-9;

    for (const bool useSteering : {false, true}) {
        TestUAV uav(spec);
        uav.setPlannedPath({spec.position, waypoint, waypoint});
        UAVSnapshot previous = uav.getSnapshot();
        for (int i = 0; i < 100 && previous.flightMode != FlightMode::Completed; ++i) {
            if (useSteering) {
                uav.updateWithSteering(step, {spec.maxSpeed, 0.0}, false, clearSegment);
            } else {
                uav.updateAlongPath(step, clearSegment);
            }
            const UAVSnapshot current = uav.getSnapshot();
            check(current.position.x >= previous.position.x && current.position.x <= waypoint.x,
                  "Movement should progress toward the waypoint without passing it.");
            check(std::abs(current.speed - previous.speed) <= spec.maxAcceleration * step + tolerance,
                  "Acceleration and braking should stay within the per-step limit.");
            previous = current;
        }
        check(near(previous.position.x, waypoint.x) && near(previous.position.y, waypoint.y) &&
              previous.speed == 0.0 && previous.flightMode == FlightMode::Completed &&
              previous.plannedPath.empty(), "The UAV should stop exactly at the final waypoint.");

        TestUAV fastApproach(spec);
        fastApproach.setPlannedPath({waypoint});
        fastApproach.setVelocity({spec.maxSpeed, 0.0});
        if (useSteering) {
            fastApproach.updateWithSteering(0.25, {spec.maxSpeed, 0.0}, false, clearSegment);
        } else {
            fastApproach.updateAlongPath(0.25, clearSegment);
        }
        const UAVSnapshot arrived = fastApproach.getSnapshot();
        check(arrived.position.distanceTo(waypoint) == 0.0 && arrived.speed == 0.0 &&
              arrived.flightMode == FlightMode::Completed,
              "The waypoint should stop a fast approach even when the braking distance is too long.");
    }
}

void testPathAndInvalidInput() {
    TestUAV uav(exampleSpec());
    uav.setPlannedPath({{25.0, 30.0}, {50.0, 40.0}});
    UAVSnapshot copy = uav.getSnapshot();
    copy.plannedPath.clear();

    const double nan = std::numeric_limits<double>::quiet_NaN();
    expectInvalidArgument([&] { uav.setPlannedPath({{25.0, 30.0}, {nan, 0.0}}); });
    expectInvalidArgument([&] { uav.setTarget({nan, 0.0}); });
    check(uav.getSnapshot().plannedPath.size() == 2 && near(uav.getSnapshot().target.x, 50.0),
          "Snapshot edits and invalid commands should leave the active route intact.");

    uav.setTarget({60.0, 45.0});
    const UAVSnapshot retargeted = uav.getSnapshot();
    check(retargeted.plannedPath.empty() && near(retargeted.target.x, 60.0),
          "Changing the target should invalidate the previous route.");

    uav.setVelocity({10.0, 0.0});
    expectInvalidArgument([&] { uav.setVelocity({nan, 0.0}); });
    expectInvalidArgument([&] { uav.update(0.0); });
    expectInvalidArgument([&] { uav.update(nan); });
    expectInvalidArgument([&] { uav.update(std::numeric_limits<double>::max()); });
    check(near(uav.getSnapshot().velocity.x, 10.0) && near(uav.getPosition().x, 10.0) &&
          near(uav.getGpsPosition().x, 10.0), "Invalid movement should preserve the last valid state.");

    UAVSpec invalid = exampleSpec();
    invalid.maxSpeed = -1.0;
    expectInvalidArgument([&] { TestUAV rejected(invalid); });

    invalid = exampleSpec();
    invalid.maxTurnRateRadPerSec = 0.0;
    expectInvalidArgument([&] { TestUAV rejected(invalid); });

    invalid = exampleSpec();
    invalid.maxAcceleration = std::numeric_limits<double>::infinity();
    expectInvalidArgument([&] { TestUAV rejected(invalid); });
}

void testWaypointTurnsKeepMoving() {
    UAVSpec spec = exampleSpec();
    spec.maxAcceleration = 4.0;
    spec.maxTurnRateRadPerSec = 1.5;
    const Vec2 corner{20.0, 20.0};
    const Vec2 goal{20.0, 30.0};
    constexpr double dt = 0.05;
    constexpr double tolerance = 1e-9;

    for (bool allowCutback : {true, false}) {
        TestUAV uav(spec);
        uav.setPlannedPath({corner, goal});
        const auto allowsMovement = [allowCutback, corner](Vec2 from, Vec2 to) {
            return allowCutback || (near(from.y, corner.y) && near(to.y, corner.y)) ||
                (near(from.x, corner.x) && near(to.x, corner.x));
        };
        auto previous = uav.getSnapshot();
        bool roundedCorner = false;
        bool stoppedAtCorner = false;
        for (int tick = 0; tick < 300 && previous.flightMode != FlightMode::Completed; ++tick) {
            uav.updateAlongPath(dt, allowsMovement);
            const auto current = uav.getSnapshot();
            check(std::abs(current.speed - previous.speed) <= spec.maxAcceleration * dt + tolerance,
                  "A corner should respect the longitudinal acceleration limit");
            check(std::abs(std::remainder(current.headingRad - previous.headingRad, 2.0 * pi)) <=
                  spec.maxTurnRateRadPerSec * dt + tolerance, "A corner should respect the turn rate");
            if (current.position.y > corner.y + tolerance && current.position.x < corner.x - tolerance) {
                check(allowCutback && current.speed > 0.0, "A clear corner should be rounded while moving");
                roundedCorner = true;
            }
            if (current.position.distanceTo(corner) == 0.0 && current.speed == 0.0) {
                stoppedAtCorner = true;
            }
            previous = current;
        }
        check(roundedCorner == allowCutback && stoppedAtCorner != allowCutback,
              "Keep moving through clear turns and stop when there is no room to turn");
        check(previous.flightMode == FlightMode::Completed && previous.position.distanceTo(goal) == 0.0 &&
              previous.speed == 0.0, "Both turns should finish at rest at the exact goal");
    }
}

void testWaypointSteeringUsesTighterClearTurn() {
    UAVSpec spec = exampleSpec();
    spec.maxAcceleration = 4.0;
    spec.maxTurnRateRadPerSec = 1.5;
    const Vec2 corner{10.5, 20.0};
    const Vec2 goal{10.5, 20.5};
    constexpr double dt = 0.01;
    constexpr double speedLimit = 0.6;
    const auto allowsMovement = [corner](Vec2 from, Vec2 to) {
        return (near(from.y, corner.y) && near(to.y, corner.y)) ||
            (near(from.x, corner.x) && near(to.x, corner.x)) ||
            (from.distanceTo(corner) < 0.07 && to.distanceTo(corner) < 0.07);
    };

    TestUAV uav(spec);
    uav.setPlannedPath({corner, corner, goal});
    auto current = uav.getSnapshot();
    bool roundedCorner = false;
    for (int tick = 0; tick < 500 && current.flightMode != FlightMode::Completed; ++tick) {
        const auto previous = current;
        const Vec2 towardWaypoint = previous.plannedPath.front() - previous.position;
        uav.updateWithSteering(dt, towardWaypoint.normalized() * speedLimit, false, allowsMovement);
        current = uav.getSnapshot();
        check(current.speed <= speedLimit + 1e-9 &&
              std::abs(current.speed - previous.speed) <= spec.maxAcceleration * dt + 1e-9,
              "Waypoint steering should honor its speed cap and the UAV acceleration limit");
        check(std::abs(std::remainder(current.headingRad - previous.headingRad, 2.0 * pi)) <=
              spec.maxTurnRateRadPerSec * dt + 1e-9, "Waypoint steering should honor the turn-rate limit");
        if (current.position.y > corner.y + 1e-9 && current.position.x < corner.x - 1e-9) {
            check(current.speed > 0.0 && current.position.distanceTo(corner) < 0.07,
                  "Repeated commands should keep the UAV moving along the smaller clear arc");
            roundedCorner = true;
        }
    }
    check(roundedCorner && current.flightMode == FlightMode::Completed && current.speed == 0.0 &&
          current.position.distanceTo(goal) == 0.0,
          "Short steered turns should keep moving and stop at the exact final waypoint");
}

void testSharpSteeringReducesSpeed() {
    UAVSpec spec = exampleSpec();
    spec.maxAcceleration = 4.0;
    spec.maxTurnRateRadPerSec = 1.0;
    const auto clearSegment = [](Vec2, Vec2) { return true; };

    TestUAV uav(spec);
    uav.setPlannedPath({{90.0, 20.0}});
    uav.setVelocity({10.0, 0.0});
    const auto before = uav.getSnapshot();
    uav.updateWithSteering(0.1, {0.0, 10.0}, true, clearSegment);
    const auto after = uav.getSnapshot();
    check(after.speed < before.speed && after.speed > 0.0 &&
          before.speed - after.speed <= spec.maxAcceleration * 0.1 + 1e-9,
          "Sharp avoidance steering decelerates smoothly");
    check(std::abs(after.headingRad - before.headingRad) <= spec.maxTurnRateRadPerSec * 0.1 + 1e-9,
          "Sharp avoidance steering continues respecting turn-rate constraints");

    TestUAV straight(spec);
    straight.setPlannedPath({{90.0, 20.0}});
    straight.setVelocity({10.0, 0.0});
    straight.updateWithSteering(0.1, {10.0, 0.0}, true, clearSegment);
    check(near(straight.getSnapshot().speed, 10.0),
          "Straight steering does not unnecessarily reduce speed");
}

void testReplacingRoutePreservesSpeed() {
    TestUAV uav(exampleSpec());
    uav.setPlannedPath({{40.0, 20.0}});
    uav.updateAlongPath(0.25);
    const auto moving = uav.getSnapshot();
    uav.setPlannedPath({{25.0, 20.0}, {50.0, 20.0}});
    check(moving.speed > 0.0 && uav.getSnapshot().speed == moving.speed,
          "Installing a replacement route should preserve the current speed");

    auto current = uav.getSnapshot();
    bool crossed = false;
    for (int tick = 0; tick < 120 && current.flightMode != FlightMode::Completed; ++tick) {
        const double previousX = current.position.x;
        uav.updateAlongPath(0.05);
        current = uav.getSnapshot();
        if (previousX < 25.0 && current.position.x >= 25.0) {
            check(near(current.speed, current.maxSpeed), "A straight intermediate waypoint needs no braking");
            crossed = true;
        }
    }
    check(crossed && current.position.distanceTo({50.0, 20.0}) == 0.0 && current.speed == 0.0,
          "The replacement route should stop only at its goal");
}

void testAvoidanceCrossesNextLeg() {
    const auto fly = [](bool blocked, bool shared) {
        TestUAV uav(exampleSpec());
        uav.setPlannedPath({{10.0, 19.7}, {50.0, 31.7}});
        uav.setVelocity({10.0, 0.0});
        uav.updateWithSteering(0.15, {10.0, 0.0}, true, [blocked](Vec2, Vec2 end) {
            return !blocked || end.y < 30.0;
        }, shared);
        const auto u = uav.getSnapshot();
        check(near(u.position.x, 11.5), "Rejoining a leg must not apply movement twice.");
        return u.plannedPath.size();
    };
    check(fly(false, false) == 1, "An independent flight can rejoin the crossed outbound leg.");
    check(fly(true, false) == 2, "A blocked connection must keep the waypoint.");
    check(fly(false, true) == 2, "A shared mission must retain its coordinated waypoints.");
}

void testSteeringNearTangent() {
    auto spec = exampleSpec();
    spec.position = {714.779, 295.063};
    spec.maxSpeed = 42.0;
    TestUAV uav(spec);
    const auto cruise = [](double angle) { return Vec2{std::cos(angle), std::sin(angle)} * 42.0; };
    uav.setVelocity(cruise(0.873));
    uav.updateWithSteering(0.05, cruise(0.877), true, [](Vec2, Vec2 end) {
        return end.distanceTo({690.0, 340.0}) > 48.0;
    });
    const auto u = uav.getSnapshot();
    check(near(u.headingRad, 0.873) && near(u.speed, 39.0),
          "Keep the safe heading and brake when a slight turn consumes the remaining stopping room.");
}

void testAvoidanceReleaseBeforeCorner() {
    for (double dt : {0.05, 0.025}) {
        auto spec = exampleSpec();
        spec.maxSpeed = 50.0;
        spec.position = {537.58735796, 222.41264204};
        TestUAV uav(spec);
        const Vec2 direction = Vec2{1.0, -1.0}.normalized();
        const Vec2 goal{590.0, 190.0};
        uav.setPlannedPath({{550.0, 210.0}, {570.0, 210.0}, goal});
        uav.setVelocity(direction * 37.159324463);
        auto previous = uav.getSnapshot();
        for (int i = 0; i < 300 && previous.flightMode != FlightMode::Completed; ++i) {
            if (i * dt < 0.15) {
                uav.updateWithSteering(dt, direction * spec.maxSpeed, true, {});
            } else {
                uav.updateAlongPath(dt);
            }
            const auto next = uav.getSnapshot();
            check(std::abs(next.speed - previous.speed) <= spec.maxAcceleration * dt + 1e-7,
                  "Releasing avoidance near a waypoint must not dump the remaining speed.");
            check(std::abs(std::remainder(next.headingRad - previous.headingRad, 2 * pi)) <=
                  spec.maxTurnRateRadPerSec * dt + 1e-7, "The corner must respect the heading rate.");
            previous = next;
        }
        check(previous.position.distanceTo(goal) == 0.0 && previous.speed == 0.0 && !previous.landedAtBase,
              "An ordinary mission should finish at its goal without claiming a landing.");
    }
}

void testLateSpeedReductionBeforeTurn() {
    for (double dt : {0.1, 0.05, 0.025}) {
        auto spec = exampleSpec();
        spec.maxSpeed = 42.0;
        TestUAV uav(spec);
        const Vec2 corner{30.0, 20.0};
        const Vec2 goal{50.0, 40.0};
        uav.setPlannedPath({corner, goal});
        bool slowed = false;
        auto previous = uav.getSnapshot();
        for (int i = 0; i < 300 && previous.flightMode != FlightMode::Completed; ++i) {
            const Vec2 offset = corner - previous.position;
            if (previous.plannedPath.size() > 1 &&
                (slowed || offset.length() < previous.speed * previous.speed / (2 * spec.maxAcceleration))) {
                uav.updateWithSteering(dt, offset.normalized() * 6.3, false, {});
                slowed = true;
            } else {
                uav.updateAlongPath(dt);
            }
            const auto next = uav.getSnapshot();
            check(std::abs(next.speed - previous.speed) <= spec.maxAcceleration * dt + 1e-7,
                  "A late speed limit must not discard the braking profile at a turn.");
            check(std::abs(std::remainder(next.headingRad - previous.headingRad, 2 * pi)) <=
                  spec.maxTurnRateRadPerSec * dt + 1e-7, "Slowing on an arc must respect the turn rate.");
            if (slowed && next.plannedPath.size() > 1) {
                check(next.speed > 0.0 && next.speed <= previous.speed + 1e-7,
                      "The UAV should slow down without stopping on the arc.");
            }
            previous = next;
        }
        check(slowed && previous.position.distanceTo(goal) == 0.0 && previous.speed == 0.0,
              "The UAV should handle the slower command and finish at the goal.");
    }
}

void testShortStraightTransition() {
    auto spec = exampleSpec();
    spec.maxSpeed = 32;
    const Vec2 goal = spec.position + Vec2{50, 0};
    TestUAV uav(spec);
    uav.setVelocity({6.6, 0});
    uav.setPlannedPath({uav.transitionWaypoint(), goal});
    uav.updateAlongPath(0.05);
    auto before = uav.getSnapshot();
    check(near(before.speed, 9.6) && before.plannedPath.size() == 2,
          "The straight transition must be less than one braking distance ahead.");
    uav.updateWithSteering(0.05, {6.6, 0}, false, {});
    const auto after = uav.getSnapshot();
    check(near(after.speed, 6.6) && after.plannedPath.size() == 1 &&
          near(after.position.x - before.position.x, 0.405),
          "Brake across a collinear transition without stopping or losing time.");
}

void testResumeFinalLegFromRest() {
    for (const double dt : {0.025, 0.05, 0.1}) {
        const auto spec = exampleSpec();
        TestUAV uav(spec);
        const Vec2 goal = spec.position + Vec2{0, 50};
        uav.setPlannedPath({goal});
        uav.updateWithSteering(dt, {}, true, {});
        uav.updateWithSteering(dt, {0, 10}, false, {});
        const auto turn = uav.getSnapshot();
        check(turn.position.distanceTo(spec.position) == 0.0 && turn.speed == 0.0 &&
              near(turn.headingRad, dt * spec.maxTurnRateRadPerSec),
              "Resuming at rest must not move along the previous heading.");
        for (int tick = 0; tick < 300 && uav.getFlightMode() != FlightMode::Completed; ++tick) {
            uav.updateWithSteering(dt, {0, 10}, false, {});
            check(near(uav.getPosition().x, goal.x), "A resumed final leg must stay on its line.");
        }
        check(uav.getPosition().distanceTo(goal) == 0.0 && uav.getSnapshot().speed == 0.0,
              "Turning in place must still allow a complete arrival.");
    }
}

void testArcSpeedAndTimeBudget() {
    const Vec2 corner{50.0, 20.0};
    const Vec2 goal{50.0, 60.0};
    TestUAV uav(exampleSpec());
    uav.setPlannedPath({corner, goal});
    uav.updateAlongPath(3.2);
    const auto before = uav.getSnapshot();
    check(before.headingRad > 0.0 && near(before.speed, 10.0), "The fixture must start on a 10 m arc.");
    uav.updateWithSteering(0.1, (corner - before.position).normalized() * 8.0, false, {});
    const auto slower = uav.getSnapshot();
    const double ramp = (10.0 - 8.0) / 60.0;
    const double distance = 9.0 * ramp + 8.0 * (0.1 - ramp);
    check(near(slower.speed, 8.0) && near((slower.headingRad - before.headingRad) * 10.0, distance),
          "Arc travel must include the ramp and the remaining time at command speed.");
    uav.updateAlongPath(0.1);
    const auto released = uav.getSnapshot();
    check(near(released.speed, 10.0) &&
          near((released.headingRad - slower.headingRad) * 10.0, 9.0 * ramp + 10.0 * (0.1 - ramp)),
          "A temporary steering limit must not permanently slow the arc.");

    const double arcLeft = (pi / 2 - released.headingRad) * 10.0;
    uav.updateWithSteering(0.05 + ramp + (arcLeft - 9.0 * ramp) / 8.0,
                           (corner - released.position).normalized() * 8.0, false, {});
    const auto after = uav.getSnapshot();
    check(near(after.position.x, 50.0) && near(after.position.y, 30.4) && near(after.speed, 8.0),
          "Only the last 0.05 s should be spent on the outgoing leg.");

    TestUAV avoiding(exampleSpec());
    avoiding.setPlannedPath({corner, goal});
    avoiding.updateAlongPath(3.2);
    avoiding.updateWithSteering(0.05, {0.0, -10.0}, true, {});
    check(avoiding.getSnapshot().headingRad < before.headingRad &&
          avoiding.getFlightMode() == FlightMode::Evading,
          "Sideways avoidance must release the cached arc immediately.");
    avoiding.updateWithSteering(0.05, {}, false, {});
    check(avoiding.getSnapshot().speed < before.speed, "A zero command must request active braking.");
}

void testFlightBehaviorMotionRequests() {
    const PatrolBehavior patrol;
    const EvadeBehavior evade;
    const ReturnToBaseBehavior returning;
    const SteeringCommand steering{7, {3.0, 4.0}, true};

    check(patrol.computeDesiredMotion(nullptr).kind == FlightMotionKind::FollowRoute,
          "Patrol should follow its route when there is no steering command.");
    const FlightMotion patrolMotion = patrol.computeDesiredMotion(&steering);
    check(patrolMotion.kind == FlightMotionKind::Steer &&
          patrolMotion.desiredVelocity.distanceTo(steering.desiredVelocity) == 0.0,
          "Patrol should honor a steering velocity without selecting avoidance itself.");

    const FlightMotion avoidanceMotion = evade.computeDesiredMotion(&steering);
    check(avoidanceMotion.kind == FlightMotionKind::Evade &&
          avoidanceMotion.desiredVelocity.distanceTo(steering.desiredVelocity) == 0.0 &&
          evade.computeDesiredMotion(nullptr).kind == FlightMotionKind::FollowRoute,
          "Avoidance should use the commanded velocity and fall back to the route without a command.");

    check(returning.computeDesiredMotion(&steering).kind == FlightMotionKind::FollowRoute,
          "Return-to-base should follow the route regardless of steering.");
}

} // namespace

int main() {
    testMovementAndSnapshot();
    testShortestTurnAcrossPi();
    testSteeringAcceleratesAndBrakes();
    testAccelerationAndWaypointArrival();
    testPathAndInvalidInput();
    testWaypointTurnsKeepMoving();
    testWaypointSteeringUsesTighterClearTurn();
    testSharpSteeringReducesSpeed();
    testReplacingRoutePreservesSpeed();
    testAvoidanceReleaseBeforeCorner();
    testLateSpeedReductionBeforeTurn();
    testArcSpeedAndTimeBudget();
    testShortStraightTransition();
    testResumeFinalLegFromRest();
    testSteeringNearTangent();
    testAvoidanceCrossesNextLeg();
    testFlightBehaviorMotionRequests();
}
