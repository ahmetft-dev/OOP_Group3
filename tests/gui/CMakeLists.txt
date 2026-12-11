set(CMAKE_AUTOMOC ON)

add_executable(test_mainwindow
    main.cpp
)

target_link_libraries(test_mainwindow PRIVATE
    aerogrid_gui
)