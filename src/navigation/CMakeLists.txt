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
