set(CMAKE_AUTOMOC ON)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

file(GLOB GUI_HEADERS "${PROJECT_SOURCE_DIR}/include/gui/*.h")
file(GLOB GUI_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")

add_library(aerogrid_gui STATIC
    ${GUI_HEADERS}
    ${GUI_SOURCES}
)

target_include_directories(aerogrid_gui PUBLIC
    "${PROJECT_SOURCE_DIR}/include"
    "${PROJECT_SOURCE_DIR}/include/gui"
)

target_link_libraries(aerogrid_gui PUBLIC
    Qt6::Widgets
    aerogrid_core
    aerogrid_navigation
)