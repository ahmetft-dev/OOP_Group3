set(CMAKE_AUTOMOC ON)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

file(GLOB GUI_HEADERS CONFIGURE_DEPENDS "${PROJECT_SOURCE_DIR}/include/gui/*.h")
file(GLOB GUI_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")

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
    aerogrid_io
    aerogrid_telemetry
)

if(TARGET aerogrid_telemetry_qt)
    target_link_libraries(aerogrid_gui PUBLIC aerogrid_telemetry_qt)
    target_compile_definitions(aerogrid_gui PUBLIC AEROGRID_HAS_TELEMETRY_QT=1)
endif()

if(EXISTS "${PROJECT_SOURCE_DIR}/apps/gui/main.cpp")
    add_executable(aerogrid_gui_app
        "${PROJECT_SOURCE_DIR}/apps/gui/main.cpp"
    )
    target_link_libraries(aerogrid_gui_app PRIVATE
        aerogrid_gui
    )
    if(EXISTS "${PROJECT_SOURCE_DIR}/data/scenarios")
        add_custom_command(TARGET aerogrid_gui_app POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${PROJECT_SOURCE_DIR}/data/scenarios"
                "$<TARGET_FILE_DIR:aerogrid_gui_app>/data/scenarios"
            COMMENT "Copying scenarios next to aerogrid_gui_app"
        )
    endif()
endif()