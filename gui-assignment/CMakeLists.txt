cmake_minimum_required(VERSION 3.16)
project(CENG201_ParkingLotGUI LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets)

add_library(parking_model STATIC
    model/Vehicle.cpp
    model/Car.cpp
    model/ElectricCar.cpp
    model/Motorcycle.cpp
    model/ParkingSpot.cpp
    model/ParkingLot.cpp
)
target_include_directories(parking_model PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/model")

add_library(parking_controller STATIC gui/ParkingController.cpp)
target_include_directories(parking_controller PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/gui")
target_link_libraries(parking_controller PUBLIC parking_model)

add_executable(parking_lot_gui
    gui/main.cpp
    gui/MainWindow.cpp
    gui/AddVehicleDialog.cpp
    gui/LotCanvas.cpp
    gui/Theme.h
    gui/LotCanvas.h
    gui/MainWindow.h
    gui/AddVehicleDialog.h
)
target_link_libraries(parking_lot_gui PRIVATE parking_controller Qt${QT_VERSION_MAJOR}::Widgets)

include(CTest)
if(BUILD_TESTING)
    add_executable(parking_controller_test tests/ParkingControllerTest.cpp)
    target_link_libraries(parking_controller_test PRIVATE parking_controller)
    add_test(NAME ParkingControllerTest COMMAND parking_controller_test)
endif()
