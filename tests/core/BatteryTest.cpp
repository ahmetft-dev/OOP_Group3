#include <iostream>
#include "CoreCheck.h"
#include <stdexcept>
#include <cmath>
#include "core/Battery.h"

using namespace std;

int main() {

    // Test 1: Initial battery
    Battery battery(100.0);

    CORE_CHECK(battery.percentage() == 100.0);
    cout << "Test 1 passed: Initial battery" << endl;

    // Test 2: Energy consumption
    battery.consumeWh(30.0);

    CORE_CHECK(battery.remainingEnergyWh() == 70.0);
    CORE_CHECK(abs(battery.percentage() - 70.0) < 1e-9);
    cout << "Test 2 passed: Energy consumption" << endl;

    // Test 3: Low battery
    battery.consumeWh(55.0);

    CORE_CHECK(battery.isLow());
    cout << "Test 3 passed: Low battery" << endl;

    // Test 4: Battery cannot become negative
    battery.consumeWh(100.0);

    CORE_CHECK(battery.isEmpty());
    CORE_CHECK(battery.percentage() == 0.0);
    cout << "Test 4 passed: Empty battery" << endl;

    // Test 5: Invalid capacity
    bool exceptionThrown = false;

    try {
        Battery invalidBattery(-100.0);
    }
    catch (const invalid_argument&) {
        exceptionThrown = true;
    }

    CORE_CHECK(exceptionThrown);
    cout << "Test 5 passed: Invalid capacity" << endl;

    // Test 6: Custom initial percentage
    Battery customBattery(200.0, 50.0);

    CORE_CHECK(customBattery.remainingEnergyWh() == 100.0);
    cout << "Test 6 passed: Custom initial percentage" << endl;

    // Test 7: Invalid energy consumption
    exceptionThrown = false;

    try {
        customBattery.consumeWh(-10.0);
    }
    catch (const invalid_argument&) {
        exceptionThrown = true;
    }

    CORE_CHECK(exceptionThrown);
    cout << "Test 7 passed: Invalid consumption" << endl;

    cout << "\nAll Battery tests passed!" << endl;

    return 0;
}