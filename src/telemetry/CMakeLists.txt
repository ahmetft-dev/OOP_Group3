add_library(aerogrid_telemetry STATIC
    TelemetryRecorder.cpp
    ReplayController.cpp
)

target_link_libraries(aerogrid_telemetry
    PUBLIC aerogrid_types
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(aerogrid_telemetry PRIVATE
        -Wall
        -Wextra
        -Wpedantic
    )
endif()

find_package(Qt6 COMPONENTS Widgets Charts QUIET)

if(Qt6_FOUND)
    add_library(aerogrid_telemetry_qt STATIC
        TelemetryTableModel.cpp
        ChartDashboard.cpp
        "${PROJECT_SOURCE_DIR}/include/telemetry/TelemetryTableModel.h"
        "${PROJECT_SOURCE_DIR}/include/telemetry/ChartDashboard.h"
    )

    set_target_properties(aerogrid_telemetry_qt PROPERTIES
        AUTOMOC ON
    )

    target_link_libraries(aerogrid_telemetry_qt
        PUBLIC
            aerogrid_telemetry
            Qt6::Widgets
            Qt6::Charts
    )

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(aerogrid_telemetry_qt PRIVATE
            -Wall
            -Wextra
            -Wpedantic
        )
    endif()
else()
    message(STATUS "Qt6 (Widgets, Charts) not found; skipping aerogrid_telemetry_qt target.")
endif()