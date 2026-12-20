cmake_minimum_required(VERSION 3.16)

project(qt_mavlink_offboard VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)

# Ưu tiên Qt 6 (chuẩn Tuần 3); tự động tương thích ngược với Qt 5 nếu máy chưa cài qt6-base-dev
find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Network)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Network)
message(STATUS "Sử dụng Qt ${QT_VERSION_MAJOR}.${QT_VERSION_MINOR}.${QT_VERSION_PATCH}")

# Đường dẫn thư viện header-only MAVLink v2.0 C (mặc định lấy từ cây build SITL của ArduPilot)
set(MAVLINK_INCLUDE_DIR "$ENV{HOME}/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0"
    CACHE PATH "Đường dẫn tới thư mục header MAVLink v2.0 C")

if(NOT EXISTS "${MAVLINK_INCLUDE_DIR}/ardupilotmega/mavlink.h")
    message(FATAL_ERROR "Không tìm thấy ${MAVLINK_INCLUDE_DIR}/ardupilotmega/mavlink.h. "
                        "Hãy truyền -DMAVLINK_INCLUDE_DIR=/duong/dan/toi/mavlink/v2.0")
endif()
message(STATUS "MAVLink v2.0 headers: ${MAVLINK_INCLUDE_DIR}")

add_executable(qt_mavlink_offboard
    src/main.cpp
    src/MavlinkOffboardApp.h
    src/MavlinkOffboardApp.cpp
)

# Dùng SYSTEM để bỏ cảnh báo packed-member từ header C sinh tự động của MAVLink
target_include_directories(qt_mavlink_offboard SYSTEM PRIVATE
    "${MAVLINK_INCLUDE_DIR}"
)

target_link_libraries(qt_mavlink_offboard PRIVATE
    Qt${QT_VERSION_MAJOR}::Core
    Qt${QT_VERSION_MAJOR}::Network
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(qt_mavlink_offboard PRIVATE -Wall -Wextra -Wno-address-of-packed-member)
endif()
