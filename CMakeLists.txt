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
