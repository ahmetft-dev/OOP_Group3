#include "ParkingController.h"
#include "ElectricCar.h"

#include <stdexcept>
#include <iostream>

void require(bool condition, const char* message = "Parking controller regression") {
    if (!condition) throw std::runtime_error(message);
}

namespace {

void testParkingRejectionsPreserveSpots() {
    ParkingController controller;
    using Kind = ParkingController::VehicleKind;
    constexpr int carSpot = 1;
    constexpr int motorcycleSpot = 6;
    constexpr int electricSpot = 9;

    require(controller.addVehicle("06CAR01", Kind::Car).success, "Register car");
    require(controller.addVehicle("06MOTO01", Kind::Motorcycle).success, "Register motorcycle");
    const auto* car = controller.vehicles().front().get();
    const auto* motorcycle = controller.vehicles().back().get();

    require(!controller.parkVehicle("06CAR01", 0).success, "Reject parking without a selected spot");
    require(!controller.parkVehicle("06CAR01", -1).success, "Reject parking with a negative spot ID");
    require(!controller.parkVehicle("  ", carSpot).success, "Reject parking without a selected vehicle");
    require(!controller.parkVehicle("06-CAR01", carSpot).success, "Reject a malformed parking plate");
    require(!controller.parkVehicle("06CAR01", motorcycleSpot).success, "Reject a car in a motorcycle spot");
    require(!controller.parkVehicle("06MOTO01", electricSpot).success, "Reject a motorcycle in an electric spot");

    require(controller.parkedSpotId(car) == -1, "Rejected requests must leave the car unparked");
    require(controller.parkedSpotId(motorcycle) == -1, "Rejected requests must leave the motorcycle unparked");
    require(controller.parkVehicle(" 06 car 01 ", carSpot).success, "Park using a normalized plate");
    require(controller.lot().getSpot(carSpot)->getVehicle() == car, "Car spot must contain the selected car");
    require(controller.parkVehicle("06MOTO01", motorcycleSpot).success, "Park motorcycle after rejected requests");
}

void testChargingRejectionsPreserveSessions() {
    ParkingController controller;
    using Kind = ParkingController::VehicleKind;
    constexpr int carSpot = 1;
    constexpr int electricSpot = 9;
    constexpr int emptyElectricSpot = 10;
    constexpr int unknownSpot = 13;

    require(controller.addVehicle("06CAR01", Kind::Car).success, "Register car");
    require(controller.addVehicle("06EV01", Kind::ElectricCar).success, "Register electric car");
    require(controller.parkVehicle("06CAR01", carSpot).success, "Park car in a regular spot");
    require(controller.parkVehicle("06EV01", electricSpot).success, "Park electric car in an electric spot");
    const auto* ev = dynamic_cast<const ElectricCar*>(controller.lot().getSpot(electricSpot)->getVehicle());
    require(ev != nullptr, "Electric spot must contain the electric car");

    require(!controller.stopCharging(electricSpot).success, "Reject stopping before charging has started");
    require(!ev->isCharging(), "Rejected stop must leave the electric car idle");
    require(controller.startCharging(electricSpot).success, "Start charging after a rejected stop");

    require(!controller.startCharging(0).success, "Reject starting without a selected spot");
    require(!controller.startCharging(unknownSpot).success, "Reject starting at a nonexistent spot");
    require(!controller.startCharging(emptyElectricSpot).success, "Reject starting at an empty electric spot");
    require(!controller.startCharging(carSpot).success, "Reject starting with a regular car");
    require(!controller.stopCharging(0).success, "Reject stopping without a selected spot");
    require(!controller.stopCharging(unknownSpot).success, "Reject stopping at a nonexistent spot");
    require(!controller.stopCharging(emptyElectricSpot).success, "Reject stopping at an empty electric spot");
    require(!controller.stopCharging(carSpot).success, "Reject stopping with a regular car");
    require(ev->isCharging(), "Rejections for other spots must preserve the active session");

    require(controller.stopCharging(electricSpot).success, "Stop the active session");
    require(!controller.stopCharging(electricSpot).success, "Reject stopping a second time");
    require(!ev->isCharging(), "A second stop must leave the electric car idle");
}

} // namespace

int main() {
    testParkingRejectionsPreserveSpots();
    testChargingRejectionsPreserveSessions();

    ParkingController controller;
    using Kind = ParkingController::VehicleKind;

    require(controller.lot().getSpots().size() == 12);
    require(!controller.addVehicle("  ", Kind::Car).success);
    require(!controller.addVehicle("06-ABC", Kind::Car).success);
    require(controller.addVehicle("06 abc 4545", Kind::Car).success);
    require(!controller.addVehicle("06ABC4545", Kind::Car).success);
    require(controller.addVehicle("06EV777", Kind::ElectricCar).success);
    require(controller.addVehicle("06MOTO10", Kind::Motorcycle).success);
    require(!controller.parkVehicle("UNKNOWN", 1).success);
    require(!controller.parkVehicle("06MOTO10", 1).success);
    require(!controller.parkVehicle("06ABC4545", 9).success);
    require(controller.parkVehicle("06ABC4545", 1).success);
    require(!controller.parkVehicle("06ABC4545", 2).success);
    require(!controller.parkVehicle("06EV777", 1).success);
    require(controller.parkVehicle("06EV777", 2).success);
    require(!controller.startCharging(2).success);
    require(controller.removeVehicle(2).success);
    require(controller.parkVehicle("06EV777", 9).success);
    require(controller.startCharging(9).success);
    require(!controller.startCharging(9).success);

    const auto* ev = dynamic_cast<const ElectricCar*>(controller.lot().getSpot(9)->getVehicle());
    require(ev && ev->isCharging());
    require(controller.stopCharging(9).success);
    require(!ev->isCharging());
    require(controller.startCharging(9).success);
    require(controller.removeVehicle(9).success);
    require(!ev->isCharging());
    require(!controller.stopCharging(9).success);
    require(controller.parkVehicle("06MOTO10", 6).success);
    require(!controller.parkVehicle("06MOTO10", 7).success);
    require(!controller.removeVehicle(9).success);
    require(!controller.parkVehicle("06ABC4545", 100).success);

    std::cout << "ParkingController tests passed\n";
    return 0;
}
