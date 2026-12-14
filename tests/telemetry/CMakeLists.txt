function(add_telemetry_test target source test_name)
    add_executable(${target} ${source})

    target_link_libraries(${target}
        PRIVATE aerogrid_telemetry
    )

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
        )
    endif()

    add_test(NAME ${test_name} COMMAND ${target})
endfunction()

add_telemetry_test(telemetry_recorder_test TelemetryRecorderTest.cpp TelemetryRecorderTest)
add_telemetry_test(replay_controller_test ReplayControllerTest.cpp TelemetryReplayControllerTest)

if(TARGET aerogrid_telemetry_qt)
    add_executable(telemetry_qt_test TelemetryQtTest.cpp)

    target_link_libraries(telemetry_qt_test
        PRIVATE aerogrid_telemetry_qt
    )

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(telemetry_qt_test PRIVATE
            -Wall
            -Wextra
            -Wpedantic
        )
    endif()

    add_test(NAME TelemetryQtTest COMMAND telemetry_qt_test)
    set_tests_properties(TelemetryQtTest PROPERTIES
        ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
    )
endif()