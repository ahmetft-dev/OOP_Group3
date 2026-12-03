function(add_core_test target source test_name)
    add_executable(${target} ${source})

    target_link_libraries(${target}
        PRIVATE aerogrid_core
    )

    add_test(NAME ${test_name} COMMAND ${target})
endfunction()

add_core_test(core_test main.cpp CoreTest)
add_core_test(battery_test BatteryTest.cpp BatteryTest)
add_core_test(sensor_test SensorTest.cpp SensorTest)
add_core_test(interfaces_test InterfacesTest.cpp InterfacesTest)
add_core_test(uav_test UAVTest.cpp UAVTest)
add_core_test(uav_types_test UAVTypesTest.cpp UAVTypesTest)
add_core_test(simulation_engine_test SimulationEngineTest.cpp SimulationEngineTest)
