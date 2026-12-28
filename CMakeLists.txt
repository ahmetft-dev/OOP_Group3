cmake_minimum_required(VERSION 3.16)

project(AeroGrid LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Shared headers do not require linking the Core implementation.
add_library(aerogrid_types INTERFACE)
target_include_directories(aerogrid_types INTERFACE
    "${PROJECT_SOURCE_DIR}/include"
)

include(CTest)

option(AEROGRID_BUILD_NAVIGATION "Build the Navigation module" OFF)
option(AEROGRID_BUILD_IO "Build the Scenario IO module" OFF)
option(AEROGRID_BUILD_TELEMETRY "Build the Telemetry module" OFF)
option(AEROGRID_BUILD_GUI "Build the GUI module" OFF)
option(AEROGRID_BUILD_CORE_DEMO "Build the Core and Navigation console demo" OFF)

if(AEROGRID_BUILD_GUI)
    # A GUI build always includes its runtime, scenario loader and charts.
    set(AEROGRID_BUILD_NAVIGATION ON)
    set(AEROGRID_BUILD_IO ON)
    set(AEROGRID_BUILD_TELEMETRY ON)
    find_package(Qt6 REQUIRED COMPONENTS Widgets Charts)
endif()

# Core is always built and remains independent of Qt.
add_subdirectory(src/core)

if(BUILD_TESTING)
    add_subdirectory(tests/core)
endif()

# Optional modules provide their own sources, dependencies and tests.
foreach(module navigation io telemetry gui)
    string(TOUPPER "${module}" module_upper)

    if(AEROGRID_BUILD_${module_upper})
        if(NOT EXISTS "${PROJECT_SOURCE_DIR}/src/${module}/CMakeLists.txt")
            message(FATAL_ERROR
                "AEROGRID_BUILD_${module_upper}=ON requires "
                "src/${module}/CMakeLists.txt."
            )
        endif()

        add_subdirectory(src/${module})

        if(BUILD_TESTING AND
           EXISTS "${PROJECT_SOURCE_DIR}/tests/${module}/CMakeLists.txt")
            add_subdirectory(tests/${module})
        endif()
    endif()
endforeach()

if(BUILD_TESTING AND TARGET aerogrid_navigation AND TARGET aerogrid_io)
    add_executable(core_flight_test tests/core/CoreFlightTest.cpp)
    target_link_libraries(core_flight_test PRIVATE aerogrid_core aerogrid_navigation aerogrid_io)
    target_compile_definitions(core_flight_test PRIVATE SCENARIO_DIR="${PROJECT_SOURCE_DIR}/data/scenarios")
    add_test(NAME CoreFlightTest COMMAND core_flight_test)
endif()

if(AEROGRID_BUILD_GUI AND NOT TARGET aerogrid_app)
    # The current Qt entry point is also used by the interactive test launcher.
    # Keep the application available without Qt Test or BUILD_TESTING.
    add_executable(aerogrid_app tests/gui/main.cpp)
    target_link_libraries(aerogrid_app PRIVATE aerogrid_gui)
    # main.cpp looks up ../../../data/scenarios relative to the executable.
    set_target_properties(aerogrid_app PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/app/bin/$<CONFIG>")
    add_custom_command(TARGET aerogrid_app POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${PROJECT_SOURCE_DIR}/data/scenarios" "${CMAKE_BINARY_DIR}/data/scenarios"
        VERBATIM)
endif()

if(AEROGRID_BUILD_CORE_DEMO)
    if(NOT TARGET aerogrid_navigation_runtime)
        message(FATAL_ERROR "AEROGRID_BUILD_CORE_DEMO requires AEROGRID_BUILD_NAVIGATION=ON.")
    endif()

    add_executable(aerogrid_core_demo examples/core_demo.cpp)
    target_link_libraries(aerogrid_core_demo PRIVATE aerogrid_navigation_runtime)

    if(BUILD_TESTING)
        add_test(NAME CoreDemo COMMAND aerogrid_core_demo)
    endif()
endif()
