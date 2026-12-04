add_library(aerogrid_navigation STATIC
    GridMap.cpp
    AStarSolver.cpp
    DynamicReplanner.cpp
    BoidsCalculator.cpp
    CollisionAvoidance.cpp
    FormationController.cpp
    CommNetworkGraph.cpp
    RelayCoordinator.cpp
    NavigationService.cpp
)

target_link_libraries(aerogrid_navigation
    PUBLIC aerogrid_types
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(aerogrid_navigation PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Werror
    )
endif()

add_library(aerogrid_navigation_runtime STATIC
    NavigationRuntime.cpp
)

target_link_libraries(aerogrid_navigation_runtime
    PUBLIC
        aerogrid_navigation
        aerogrid_core
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(aerogrid_navigation_runtime PRIVATE
        -Wall -Wextra -Wpedantic -Werror
    )
endif()
