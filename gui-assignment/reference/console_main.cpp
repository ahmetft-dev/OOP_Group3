#include <iostream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>
#include <algorithm>
#include <cctype>

#include "ParkingLot.h"
#include "Car.h"
#include "ElectricCar.h"
#include "Motorcycle.h"

using namespace std;

string spotTypeToString(SpotType type) {
    switch (type) {
        case SpotType::Car:
            return "Car";
        case SpotType::Motorcycle:
            return "Motorcycle";
        case SpotType::Electric:
            return "Electric";
    }

    return "Unknown";
}

string normalizePlate(string plate) {
    plate.erase(
        remove_if(
            plate.begin(),
            plate.end(),
            [](unsigned char c) {
                return isspace(c);
            }),
        plate.end()
    );

    transform(
        plate.begin(),
        plate.end(),
        plate.begin(),
        [](unsigned char c) {
            return static_cast<char>(toupper(c));
        }
    );

    return plate;
}

bool plateExists(
    const vector<unique_ptr<Vehicle>>& vehicles,
    const string& plate
) {
    for (const auto& vehicle : vehicles) {
        if (vehicle->getPlate() == plate) {
            return true;
        }
    }

    return false;
}

void displayParkingLot(const ParkingLot& parkingLot) {
    cout << "\n============================================================\n";
    cout << "                    PARKING LOT STATUS\n";
    cout << "============================================================\n";

    cout << left
         << setw(8)  << "Spot"
         << setw(14) << "Spot Type"
         << setw(18) << "Vehicle"
         << setw(16) << "Plate"
         << setw(12) << "Status"
         << '\n';

    cout << "------------------------------------------------------------\n";

    for (const ParkingSpot& spot : parkingLot.getSpots()) {
        cout << left
             << setw(8)  << spot.getId()
             << setw(14) << spotTypeToString(spot.getType());

        if (!spot.isOccupied()) {
            cout << setw(18) << "-"
                 << setw(16) << "-"
                 << setw(12) << "EMPTY";
        } else {
            Vehicle* vehicle = spot.getVehicle();

            cout << setw(18) << vehicle->getType()
                 << setw(16) << vehicle->getPlate();

            ElectricCar* electricCar =
                dynamic_cast<ElectricCar*>(vehicle);

            if (electricCar != nullptr && electricCar->isCharging()) {
                cout << setw(12) << "CHARGING";
            } else {
                cout << setw(12) << "PARKED";
            }
        }

        cout << '\n';
    }

    cout << "============================================================\n";
}

void listVehicles(const vector<unique_ptr<Vehicle>>& vehicles) {
    cout << "\nRegistered Vehicles\n";
    cout << "--------------------------------------\n";

    if (vehicles.empty()) {
        cout << "No vehicles have been created yet.\n";
        return;
    }

    for (size_t i = 0; i < vehicles.size(); ++i) {
        cout << i + 1 << ". "
             << setw(18) << left << vehicles[i]->getType()
             << vehicles[i]->getPlate()
             << '\n';
    }
}

Vehicle* findVehicleByPlate(
    vector<unique_ptr<Vehicle>>& vehicles,
    const string& plate
) {
    for (auto& vehicle : vehicles) {
        if (vehicle->getPlate() == plate) {
            return vehicle.get();
        }
    }

    return nullptr;
}

bool vehicleIsAlreadyParked(
    const ParkingLot& parkingLot,
    const Vehicle* vehicle
) {
    for (const ParkingSpot& spot : parkingLot.getSpots()) {
        if (spot.getVehicle() == vehicle) {
            return true;
        }
    }

    return false;
}

void addVehicle(vector<unique_ptr<Vehicle>>& vehicles) {
    int choice;
    string plate;

    cout << "\nVehicle Type\n";
    cout << "1. Car\n";
    cout << "2. Electric Car\n";
    cout << "3. Motorcycle\n";
    cout << "Choice: ";
    cin >> choice;

    cout << "Plate (example: 06ABC4545): ";
    cin >> plate;

    plate = normalizePlate(plate);

    if (plate.empty()) {
        cout << "Invalid plate.\n";
        return;
    }

    if (plateExists(vehicles, plate)) {
        cout << "A vehicle with this plate already exists.\n";
        return;
    }

    switch (choice) {
        case 1:
            vehicles.push_back(std::unique_ptr<Vehicle>(new Car(plate)));
            break;

        case 2:
            vehicles.push_back(std::unique_ptr<Vehicle>(new ElectricCar(plate)));
            break;

        case 3:
            vehicles.push_back(std::unique_ptr<Vehicle>(new Motorcycle(plate)));
            break;

        default:
            cout << "Invalid vehicle type.\n";
            return;
    }

    cout << "Vehicle added successfully.\n";
}

void parkVehicle(
    ParkingLot& parkingLot,
    vector<unique_ptr<Vehicle>>& vehicles
) {
    string plate;
    int spotId;

    cout << "Plate: ";
    cin >> plate;
    plate = normalizePlate(plate);

    Vehicle* vehicle = findVehicleByPlate(vehicles, plate);

    if (vehicle == nullptr) {
        cout << "Vehicle not found.\n";
        return;
    }

    if (vehicleIsAlreadyParked(parkingLot, vehicle)) {
        cout << "This vehicle is already parked.\n";
        return;
    }

    cout << "Spot ID: ";
    cin >> spotId;

    ParkingSpot* spot = parkingLot.getSpot(spotId);

    if (spot == nullptr) {
        cout << "Invalid spot ID.\n";
        return;
    }

    if (spot->isOccupied()) {
        cout << "This spot is already occupied.\n";
        return;
    }

    if (!parkingLot.parkVehicle(vehicle, spotId)) {
        cout << "This vehicle cannot park in the selected spot.\n";
        return;
    }

    cout << vehicle->getType()
         << " " << vehicle->getPlate()
         << " parked in spot " << spotId << ".\n";
}

void removeVehicle(ParkingLot& parkingLot) {
    int spotId;

    cout << "Spot ID: ";
    cin >> spotId;

    Vehicle* vehicle = parkingLot.removeVehicle(spotId);

    if (vehicle == nullptr) {
        cout << "The selected spot is invalid or already empty.\n";
        return;
    }

    cout << vehicle->getType()
         << " " << vehicle->getPlate()
         << " left the parking lot.\n";
}

void startCharging(ParkingLot& parkingLot) {
    int spotId;

    cout << "Electric spot ID: ";
    cin >> spotId;

    ParkingSpot* spot = parkingLot.getSpot(spotId);

    if (spot == nullptr) {
        cout << "Invalid spot ID.\n";
        return;
    }

    ElectricCar* electricCar =
        dynamic_cast<ElectricCar*>(spot->getVehicle());

    if (spot->getType() != SpotType::Electric ||
        electricCar == nullptr) {
        cout << "Charging is only available for an Electric Car "
                "parked in an Electric spot.\n";
        return;
    }

    if (electricCar->isCharging()) {
        cout << "This vehicle is already charging.\n";
        return;
    }

    if (parkingLot.startCharging(spotId)) {
        cout << electricCar->getPlate()
             << " started charging.\n";
    }
}

void stopCharging(ParkingLot& parkingLot) {
    int spotId;

    cout << "Spot ID: ";
    cin >> spotId;

    ParkingSpot* spot = parkingLot.getSpot(spotId);

    if (spot == nullptr) {
        cout << "Invalid spot ID.\n";
        return;
    }

    ElectricCar* electricCar =
        dynamic_cast<ElectricCar*>(spot->getVehicle());

    if (electricCar == nullptr || !electricCar->isCharging()) {
        cout << "There is no charging vehicle in this spot.\n";
        return;
    }

    if (parkingLot.stopCharging(spotId)) {
        cout << electricCar->getPlate()
             << " stopped charging.\n";
    }
}

int main() {
    ParkingLot parkingLot;
    vector<unique_ptr<Vehicle>> vehicles;

    // Parking lot configuration.
    // These spots can later be represented visually in the Qt GUI.
    parkingLot.addSpot(SpotType::Car);
    parkingLot.addSpot(SpotType::Car);
    parkingLot.addSpot(SpotType::Car);
    parkingLot.addSpot(SpotType::Electric);
    parkingLot.addSpot(SpotType::Electric);
    parkingLot.addSpot(SpotType::Motorcycle);
    parkingLot.addSpot(SpotType::Motorcycle);
    parkingLot.addSpot(SpotType::Car);

    // A few initial vehicles for easy testing.
    vehicles.push_back(std::unique_ptr<Vehicle>(new Car("06ABC4545")));
    vehicles.push_back(std::unique_ptr<Vehicle>(new ElectricCar("06EV2026")));
    vehicles.push_back(std::unique_ptr<Vehicle>(new Motorcycle("34MTR123")));

    int choice;

    do {
        cout << "\n\n========== PARKING LOT SIMULATOR ==========\n";
        cout << "1. Display parking lot\n";
        cout << "2. List registered vehicles\n";
        cout << "3. Add a new vehicle\n";
        cout << "4. Park a vehicle\n";
        cout << "5. Remove a vehicle\n";
        cout << "6. Start charging\n";
        cout << "7. Stop charging\n";
        cout << "0. Exit\n";
        cout << "Choice: ";

        cin >> choice;

        switch (choice) {
            case 1:
                displayParkingLot(parkingLot);
                break;

            case 2:
                listVehicles(vehicles);
                break;

            case 3:
                addVehicle(vehicles);
                break;

            case 4:
                displayParkingLot(parkingLot);
                parkVehicle(parkingLot, vehicles);
                break;

            case 5:
                displayParkingLot(parkingLot);
                removeVehicle(parkingLot);
                break;

            case 6:
                displayParkingLot(parkingLot);
                startCharging(parkingLot);
                break;

            case 7:
                displayParkingLot(parkingLot);
                stopCharging(parkingLot);
                break;

            case 0:
                cout << "Goodbye.\n";
                break;

            default:
                cout << "Invalid choice.\n";
        }

    } while (choice != 0);

    return 0;
}
