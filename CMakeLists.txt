cmake_minimum_required(VERSION 3.16)

project(AeroGrid LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Core Library
add_library(aerogrid_core STATIC
    src/core/SimEntity.cpp
    src/core/Battery.cpp
)

target_include_directories(aerogrid_core PUBLIC include)

# Testing
enable_testing()

# SimEntity Test
add_executable(core_test
    tests/core/main.cpp
)

target_link_libraries(core_test PRIVATE aerogrid_core)

add_test(NAME CoreTest COMMAND core_test)

# Battery Test
add_executable(battery_test
    tests/core/BatteryTest.cpp
)

target_link_libraries(battery_test PRIVATE aerogrid_core)

add_test(NAME BatteryTest COMMAND battery_test)