cmake_minimum_required(version 3.16)
project(mini_qt_mavlink LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Network)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Network)

set(MAVLINK_DIR"$ENV{HOME}/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0")

add_executable(mini_qt_mavlink main.cpp)
target_include_directories(mini_qt_mavlink SYSYEM PRIVATE "${MAVLINK_DIR}")

target_link_libraries(mini_qt_mavlink PRIVATE     
	Qt${QT_VERSION_MAJOR}::Core
	Qt${QT_VERSION_MAJOR}::Network
)