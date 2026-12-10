#include "core/CargoUAV.h"
#include "core/ReconUAV.h"
#include "core/RelayUAV.h"
#include "io/Scenario.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

UAVSpec exampleSpec(UAVType type) {
    UAVSpec spec;
    spec.id = 7;
    spec.type = type;
    spec.position = {10.0, 20.0};
    spec.maxSpeed = 24.0;
    spec.commRange = 140.0;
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

void checkProfile(UAV& uav, UAVType expectedType, double expectedBatteryPct) {
    uav.update(36.0);
    const UAVSnapshot snapshot = uav.getSnapshot();
    check(snapshot.type == expectedType, "Snapshot should report the concrete UAV type.");
    check(near(snapshot.batteryPct, expectedBatteryPct), "Each type should use its own power profile.");
    check(snapshot.maxSpeed == 24.0 && snapshot.commRange == 140.0,
          "Speed and radio range should still come from the scenario.");
}

void testProfiles() {
    ReconUAV recon(exampleSpec(UAVType::Recon));
    CargoUAV cargo(exampleSpec(UAVType::Cargo));
    RelayUAV relay(exampleSpec(UAVType::Relay));

    checkProfile(recon, UAVType::Recon, 99.0);
    checkProfile(cargo, UAVType::Cargo, 98.5);
    checkProfile(relay, UAVType::Relay, 98.75);
}

void testReconSensorPowerAndValidation() {
    UAVSpec spec = exampleSpec(UAVType::Recon);
    spec.sensorDuty = 0.5;
    ReconUAV recon(spec);
    checkProfile(recon, UAVType::Recon, 98.8);
    const auto status = recon.getSnapshot().recon;
    check(status && status->sensorDuty == 0.5 && !status->patrolWaypointIndex,
          "Recon should report sensor duty and keep normal missions without a patrol list.");

    for (const double invalid : {-0.1, 1.1, std::numeric_limits<double>::quiet_NaN()}) {
        spec.sensorDuty = invalid;
        try {
            ReconUAV rejected(spec);
        } catch (const std::invalid_argument&) {
            continue;
        }
        throw std::runtime_error("Recon must reject invalid sensor duty.");
    }
}

void testCargoPayloadPowerAndValidation() {
    UAVSpec spec = exampleSpec(UAVType::Cargo);
    spec.payloadWeightKg = 3.0;
    CargoUAV cargo(spec);
    checkProfile(cargo, UAVType::Cargo, 98.125);
    const auto carrying = cargo.getSnapshot().cargo;
    check(carrying && carrying->payloadWeightKg == 3.0 && !carrying->delivered,
          "Cargo still carries its package before reaching the delivery point.");

    for (const double invalid : {-1.0, std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::max()}) {
        spec.payloadWeightKg = invalid;
        try {
            CargoUAV rejected(spec);
        } catch (const std::invalid_argument&) {
            continue;
        }
        throw std::runtime_error("Cargo must reject invalid payload weights.");
    }
}

void testCargoSteeringArrival() {
    UAVSpec spec = exampleSpec(UAVType::Cargo);
    spec.payloadWeightKg = 3.0;
    spec.maxSpeed = 1.0;
    spec.maxAcceleration = 1.0;
    spec.target = {11.0, 20.0};
    CargoUAV cargo(spec);
    cargo.setPlannedPath({spec.target});
    cargo.updateWithSteering(3.0, {1.0, 0.0}, false, {});
    const UAVSnapshot arrived = cargo.getSnapshot();
    const double usedWh = (2.0 * 300.0 + 240.0) / 3600.0;
    check(arrived.position.distanceTo(spec.target) == 0.0 && arrived.cargo && arrived.cargo->delivered &&
          near(arrived.batteryPct, 100.0 - usedWh / 160.0 * 100.0),
          "Steering arrival should use loaded power until delivery and empty power afterward.");

    spec.target = spec.position;
    CargoUAV alreadyThere(spec);
    alreadyThere.setPlannedPath({});
    check(alreadyThere.getSnapshot().cargo->delivered,
          "A valid zero-length mission at the drop-off point should deliver immediately.");
}

void testBatteryDepletion() {
    UAVSpec spec = exampleSpec(UAVType::Recon);
    spec.batteryPct = 0.25;
    ReconUAV uav(spec);
    uav.setFlightMode(FlightMode::FollowingRoute);
    uav.setCommStatus(CommStatus::Connected);
    uav.setVelocity({4.0, 0.0});
    uav.update(18.0);

    const UAVSnapshot depleted = uav.getSnapshot();
    check(near(depleted.position.x, 46.0), "A depleted UAV should move only for its nine powered seconds.");
    check(depleted.batteryPct == 0.0 && depleted.speed == 0.0, "A depleted UAV should stop with zero charge.");
    check(depleted.flightMode == FlightMode::Emergency && depleted.commStatus == CommStatus::Connected,
          "Depletion should signal an emergency without changing communication status.");

    uav.setVelocity({4.0, 0.0});
    uav.update(1.0);
    check(near(uav.getPosition().x, depleted.position.x) && uav.getSnapshot().speed == 0.0,
          "A new velocity request should not move a depleted UAV.");
}

void testInvalidPositionPreservesCharge() {
    UAVSpec spec = exampleSpec(UAVType::Cargo);
    spec.maxSpeed = std::numeric_limits<double>::max();
    CargoUAV uav(spec);
    uav.setVelocity({spec.maxSpeed, 0.0});

    try {
        uav.update(2.0);
    } catch (const std::invalid_argument&) {
        const UAVSnapshot snapshot = uav.getSnapshot();
        check(snapshot.position.x == spec.position.x && snapshot.batteryPct == spec.batteryPct,
              "A rejected movement should preserve position and battery charge.");
        return;
    }
    throw std::runtime_error("An update with an unrepresentable position should fail.");
}

} // namespace

int main() {
    testProfiles();
    testReconSensorPowerAndValidation();
    testCargoPayloadPowerAndValidation();
    testCargoSteeringArrival();
    testBatteryDepletion();
    testInvalidPositionPreservesCharge();
}
