#include <iostream>
#include "CoreCheck.h"
#include <stdexcept>
#include <limits>

#include "core/GpsSensor.h"
#include "core/CommTransceiver.h"

using namespace std;

int main() {

    // Test 1: GPS initial position
    GpsSensor gps({10.0, 20.0});

    CORE_CHECK(gps.getReportedPosition().x == 10.0);
    CORE_CHECK(gps.getReportedPosition().y == 20.0);

    cout << "Test 1 passed: GPS initial position" << endl;

    // Test 2: GPS update
    gps.update({30.0, 40.0});

    CORE_CHECK(gps.getReportedPosition().x == 30.0);
    CORE_CHECK(gps.getReportedPosition().y == 40.0);

    cout << "Test 2 passed: GPS update" << endl;

    // Test 3: Invalid GPS position
    bool exceptionThrown = false;

    try {
        gps.update({
            numeric_limits<double>::infinity(),
            10.0
        });
    }
    catch (const invalid_argument&) {
        exceptionThrown = true;
    }

    CORE_CHECK(exceptionThrown);

    cout << "Test 3 passed: Invalid GPS position" << endl;

    // Test 4: Communication range
    CommTransceiver comm(200.0);

    CORE_CHECK(comm.getRange() == 200.0);

    cout << "Test 4 passed: Communication range" << endl;

    // Test 5: Update communication range
    comm.setRange(250.0);

    CORE_CHECK(comm.getRange() == 250.0);

    cout << "Test 5 passed: Range update" << endl;

    // Test 6: Invalid communication range
    exceptionThrown = false;

    try {
        comm.setRange(-50.0);
    }
    catch (const invalid_argument&) {
        exceptionThrown = true;
    }

    CORE_CHECK(exceptionThrown);
    CORE_CHECK(comm.getRange() == 250.0);

    cout << "Test 6 passed: Invalid range" << endl;

    cout << "\nAll Sensor tests passed!" << endl;

    return 0;
}