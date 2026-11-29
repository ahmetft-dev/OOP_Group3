cmake_minimum_required(VERSION 3.16)
project(AeroGrid_GUI_Test VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets)

set(ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")

# include/gui ve src/gui altındaki tüm dosyaları otomatik dahil et
file(GLOB GUI_HEADERS "${ROOT_DIR}/include/gui/*.h")
file(GLOB GUI_SOURCES "${ROOT_DIR}/src/gui/*.cpp")

add_executable(test_mainwindow
    main.cpp
    ${GUI_HEADERS}
    ${GUI_SOURCES}
)

target_include_directories(test_mainwindow PRIVATE
    "${ROOT_DIR}/include"
    "${ROOT_DIR}/include/gui"
)

target_link_libraries(test_mainwindow PRIVATE Qt6::Widgets)