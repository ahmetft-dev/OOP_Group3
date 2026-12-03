#include "core/UAV.h"
#include "io/Scenario.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace {

static_assert(std::is_abstract_v<UAV>);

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

    uav.setVelocity({12.0, 16.0});
    SimEntity& entity = uav;
    entity.update(0.5);
    uav.consumeEnergyWh(5.0);
    uav.setFlightMode(FlightMode::FollowingRoute);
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
}

} // namespace

int main() {
    testMovementAndSnapshot();
    testPathAndInvalidInput();
}
