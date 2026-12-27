function(add_navigation_test target source test_name)
    add_executable(${target} ${source})

    target_link_libraries(${target}
        PRIVATE aerogrid_navigation
    )

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
            -Werror
        )
    endif()

    add_test(NAME ${test_name} COMMAND ${target})
endfunction()

add_navigation_test(grid_map_test GridMapTest.cpp NavigationGridMapTest)
add_navigation_test(astar_solver_test AStarSolverTest.cpp NavigationAStarSolverTest)
add_navigation_test(dynamic_replanner_test DynamicReplannerTest.cpp NavigationDynamicReplannerTest)
add_navigation_test(boids_calculator_test BoidsCalculatorTest.cpp NavigationBoidsCalculatorTest)
add_navigation_test(collision_avoidance_test CollisionAvoidanceTest.cpp NavigationCollisionAvoidanceTest)
add_navigation_test(formation_controller_test FormationControllerTest.cpp NavigationFormationControllerTest)
add_navigation_test(comm_network_graph_test CommNetworkGraphTest.cpp NavigationCommNetworkGraphTest)
add_navigation_test(relay_coordinator_test RelayCoordinatorTest.cpp NavigationRelayCoordinatorTest)
add_navigation_test(navigation_service_test NavigationServiceTest.cpp NavigationServiceTest)


add_executable(navigation_core_integration_test
    NavigationCoreIntegrationTest.cpp
)

target_link_libraries(navigation_core_integration_test
    PRIVATE
        aerogrid_navigation
        aerogrid_core
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(navigation_core_integration_test PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Werror
    )
endif()

add_test(
    NAME NavigationCoreIntegrationTest
    COMMAND navigation_core_integration_test
)

add_executable(navigation_runtime_test
    NavigationRuntimeTest.cpp
)

target_link_libraries(navigation_runtime_test
    PRIVATE aerogrid_navigation_runtime
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(navigation_runtime_test PRIVATE
        -Wall -Wextra -Wpedantic -Werror
    )
endif()

add_test(
    NAME NavigationRuntimeTest
    COMMAND navigation_runtime_test
)

# Navigation-only real-flight acceptance: active Circle, 90-degree turn,
# subsequent independent missions, separation >= 20 units, 5/5 completion.
add_executable(shared_circle_mission_test SharedCircleMissionTest.cpp)
target_link_libraries(shared_circle_mission_test PRIVATE aerogrid_navigation_runtime aerogrid_io)
target_compile_definitions(shared_circle_mission_test PRIVATE
  AEROGRID_CIRCLE_SCENARIO_PATH="${PROJECT_SOURCE_DIR}/tests/navigation/fixtures/shared_circle_5uav.json")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(shared_circle_mission_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationSharedCircleMissionTest COMMAND shared_circle_mission_test)

# Separation and progress over the repository scenarios.
add_executable(separation_flight_test SeparationFlightTest.cpp)
target_link_libraries(separation_flight_test PRIVATE aerogrid_navigation_runtime aerogrid_io)
target_compile_definitions(separation_flight_test PRIVATE
  AEROGRID_SCENARIO_DIR="${PROJECT_SOURCE_DIR}/data/scenarios")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(separation_flight_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationSeparationFlightTest COMMAND separation_flight_test)

add_executable(radar_exposure_test RadarExposureTest.cpp)
target_link_libraries(radar_exposure_test PRIVATE aerogrid_navigation_runtime aerogrid_io)
target_compile_definitions(radar_exposure_test PRIVATE
  AEROGRID_CIRCLE_SCENARIO_PATH="${PROJECT_SOURCE_DIR}/tests/navigation/fixtures/shared_circle_5uav.json")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(radar_exposure_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationRadarExposureTest COMMAND radar_exposure_test)

add_executable(mission_event_test MissionEventTest.cpp)
target_link_libraries(mission_event_test PRIVATE aerogrid_navigation_runtime aerogrid_io)
target_compile_definitions(mission_event_test PRIVATE
  AEROGRID_SCENARIO_DIR="${PROJECT_SOURCE_DIR}/data/scenarios")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(mission_event_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationMissionEventTest COMMAND mission_event_test)
set_tests_properties(NavigationMissionEventTest PROPERTIES SKIP_RETURN_CODE 77)

add_executable(formation_geometry_test FormationGeometryTest.cpp)
target_link_libraries(formation_geometry_test PRIVATE aerogrid_navigation_runtime aerogrid_io)
target_compile_definitions(formation_geometry_test PRIVATE
  AEROGRID_CIRCLE_SCENARIO_PATH="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/shared_circle_5uav.json")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(formation_geometry_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationFormationGeometryTest COMMAND formation_geometry_test)

add_executable(relay_report_test RelayReportTest.cpp)
target_link_libraries(relay_report_test PRIVATE aerogrid_navigation_runtime)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(relay_report_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationRelayReportTest COMMAND relay_report_test)

add_executable(shared_target_test SharedTargetTest.cpp)
target_link_libraries(shared_target_test PRIVATE aerogrid_navigation_runtime aerogrid_io)
target_compile_definitions(shared_target_test PRIVATE
  AEROGRID_SCENARIO_DIR="${PROJECT_SOURCE_DIR}/data/scenarios")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(shared_target_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationSharedTargetTest COMMAND shared_target_test)

add_executable(formation_no_fly_test FormationNoFlyTest.cpp)
target_link_libraries(formation_no_fly_test PRIVATE aerogrid_navigation_runtime aerogrid_io)
target_compile_definitions(formation_no_fly_test PRIVATE
  AEROGRID_CIRCLE_SCENARIO_PATH="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/shared_circle_5uav.json")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(formation_no_fly_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationFormationNoFlyTest COMMAND formation_no_fly_test)

add_executable(blocked_cell_route_test BlockedCellRouteTest.cpp)
target_link_libraries(blocked_cell_route_test PRIVATE aerogrid_navigation_runtime)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(blocked_cell_route_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()
add_test(NAME NavigationBlockedCellRouteTest COMMAND blocked_cell_route_test)
