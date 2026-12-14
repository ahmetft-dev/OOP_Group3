add_library(aerogrid_io STATIC
    ScenarioValidator.cpp
    ScenarioLoader.cpp
    ScenarioManager.cpp
)

target_link_libraries(aerogrid_io
    PUBLIC aerogrid_types
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(aerogrid_io PRIVATE
        -Wall
        -Wextra
        -Wpedantic
    )
endif()