cmake_minimum_required(VERSION 3.16)
project(AeroGridGuiTest LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets)

add_executable(test_mainwindow
    test_mainwindow.cpp
    ../../src/gui/MainWindow.cpp
    ../../include/gui/MainWindow.h
)

target_include_directories(test_mainwindow PRIVATE ../../include)
target_link_libraries(test_mainwindow PRIVATE Qt6::Widgets)