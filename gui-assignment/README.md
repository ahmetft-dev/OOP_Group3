# CENG201 Parking Lot Management GUI

Desktop Qt Widgets application for managing a 12-spot parking lot with vehicle registration, type-based parking rules, electric vehicle charging sessions, and real-time lot visualization.

## Architecture

- **`model/`** — Unmodified starter OOP domain classes (`Vehicle`, `Car`, `ElectricCar`, `Motorcycle`, `ParkingSpot`, `ParkingLot`).
- **`gui/ParkingController.{h,cpp}`** — Application controller handling plate normalization, validation, parking rules, and charging state transitions.
- **`gui/MainWindow.{h,cpp}`, `LotCanvas.{h,cpp}`, `AddVehicleDialog.{h,cpp}`, `Theme.h`** — Qt Widgets interface with interactive lot canvas, vehicle registry, live occupancy metrics, and action controls.
- **`tests/ParkingControllerTest.cpp`** — Automated C++17 unit tests covering normal flows and failure/rejection scenarios.

## Parking Lot Layout

The lot initializes with **12 spots**:

| Spot IDs | Spot Type | Allowed Vehicles | Charging Supported |
| :--- | :--- | :--- | :--- |
| 1 – 5 | Car | `Car`, `ElectricCar` | No |
| 6 – 8 | Motorcycle | `Motorcycle` | No |
| 9 – 12 | Electric | `ElectricCar` | Yes |

## Prerequisites

- **C++17 compiler** (GCC/MinGW, Clang, or MSVC)
- **CMake** 3.16 or newer
- **Qt 6** (or Qt 5) with the **Widgets** module

## Setup & Build Instructions

Run all commands from the repository root.

### Windows (Qt 6 + MinGW + Ninja)

```powershell
$env:PATH = "C:\Qt\Tools\mingw1510_64\bin;C:\Qt\6.12.1\mingw_64\bin;C:\Qt\Tools\Ninja;C:\Qt\Tools\CMake_64\bin;" + $env:PATH
cmake -S gui-assignment -B gui-assignment/build -G Ninja -DCMAKE_PREFIX_PATH="C:/Qt/6.12.1/mingw_64"
cmake --build gui-assignment/build
```

Run the application:

```powershell
.\gui-assignment\build\parking_lot_gui.exe
```

### macOS / Linux

```bash
cmake -S gui-assignment -B gui-assignment/build
cmake --build gui-assignment/build
```

*(If CMake cannot find Qt automatically on macOS with Homebrew, add `-DCMAKE_PREFIX_PATH="$(brew --prefix qt)"`.)*

Run the application:

```bash
./gui-assignment/build/parking_lot_gui
```

## Running Automated Tests

After building, execute the controller unit tests with CTest:

```bash
ctest --test-dir gui-assignment/build --output-on-failure
```

Expected output: `100% tests passed, 0 tests failed out of 1` (`ParkingControllerTest`).

## Manual Test Scenarios

Use the checklist below to verify the GUI end-to-end before merging changes to `main`:

| # | Scenario | Steps | Expected Result |
| :--- | :--- | :--- | :--- |
| 1 | **Plate Normalization & Registration** | Open **Add Vehicle**, enter `06 abc 4545` as `Car`, and confirm. | Plate is normalized to `06ABC4545`, added to the vehicle list, and registered count increases by 1. |
| 2 | **Invalid / Duplicate Plate Rejection** | Try registering an empty plate (`"   "`), a plate with symbols (`06-ABC`), and a duplicate (`06ABC4545`). | Each attempt is rejected with a clear status message; vehicle list remains unchanged. |
| 3 | **Valid Parking by Type** | Register a `Car` (`06CAR01`), `Motorcycle` (`06MOTO01`), and `ElectricCar` (`06EV01`). Park them in spots `1`, `6`, and `9` respectively. | All three park successfully; canvas updates spot states, occupancy metric updates to `3/12`, and selected spot info shows each vehicle. |
| 4 | **Incompatible Spot Rejection** | Try parking a `Car` in spot `6` (Motorcycle) or `9` (Electric), and a `Motorcycle` in spot `1` (Car) or `9` (Electric). | Rejected with an incompatible spot message; spots remain empty and vehicles remain unparked. |
| 5 | **Occupied Spot & Double-Park Rejection** | Try parking another vehicle in occupied spot `1`, or parking already-parked `06CAR01` in empty spot `2`. | Rejected with an occupied/already-parked message; existing assignments remain intact. |
| 6 | **Electric Car in Regular Spot (No Charging)** | Park `06EV01` in spot `2` (Car spot) and attempt to start charging. | Parking succeeds, but **Start Charging** is rejected because spot `2` is not an electric spot. |
| 7 | **Charging Start & Stop Lifecycle** | Move `06EV01` to spot `9` (Electric), click **Start Charging**, try starting again, then click **Stop Charging** and try stopping again. | First start succeeds (active charging state shown); duplicate start is rejected; first stop succeeds; duplicate stop is rejected. |
| 8 | **Charging Failure on Non-Electric / Empty Spots** | Attempt to start or stop charging on spot `1` (regular `Car`) and empty spot `10` (Electric). | Rejected with an informative error message; any active charging session in other spots is unaffected. |
| 9 | **Vehicle Removal & Charging Cleanup** | Start charging `06EV01` in spot `9`, then remove/release the vehicle from spot `9`. Try removing from spot `9` again. | Spot `9` becomes empty, charging stops cleanly, occupancy count decreases, and a second removal is rejected. |
