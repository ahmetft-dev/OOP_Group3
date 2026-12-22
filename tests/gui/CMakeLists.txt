set(CMAKE_AUTOMOC ON)

add_executable(test_mainwindow
    main.cpp
)

target_link_libraries(test_mainwindow PRIVATE
    aerogrid_gui
)

find_package(Qt6 REQUIRED COMPONENTS Test)

add_executable(test_gui_regression
    test_gui_regression.cpp
)

target_link_libraries(test_gui_regression PRIVATE
    aerogrid_gui
    Qt6::Test
)

target_compile_definitions(test_gui_regression PRIVATE
    AEROGRID_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)

add_test(NAME GuiRegressionTest COMMAND test_gui_regression)