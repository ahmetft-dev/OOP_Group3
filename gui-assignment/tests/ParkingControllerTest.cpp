#include "ParkingController.h"
#include "ElectricCar.h"

#include <stdexcept>
#include <iostream>

void require(bool condition, const char* message = "Parking controller regression") {
    if (!condition) throw std::runtime_error(message);
}

int main() {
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
