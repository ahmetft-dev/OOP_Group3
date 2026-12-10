function(add_io_test target source test_name)
    add_executable(${target} ${source})

    target_link_libraries(${target}
        PRIVATE aerogrid_io
    )

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
        )
    endif()

    add_test(
        NAME ${test_name}
        COMMAND ${target}
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    )
endfunction()

add_io_test(scenario_validator_test ScenarioValidatorTest.cpp IoScenarioValidatorTest)
add_io_test(scenario_loader_manager_test ScenarioLoaderManagerTest.cpp IoScenarioLoaderManagerTest)