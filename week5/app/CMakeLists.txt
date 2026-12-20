cmake_minimum_required(VERSION 3.16)

project(week5_precland VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)

enable_testing()

# 1. Liên kết Qt 6 (tự tương thích ngược Qt 5 hiện có trên máy) — KHÔNG phụ thuộc OpenCV/Gazebo
find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Network)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Network)
message(STATUS "week5_precland sử dụng Qt ${QT_VERSION_MAJOR}.${QT_VERSION_MINOR}.${QT_VERSION_PATCH}")

# 2. Liên kết header-only MAVLink v2.0 C từ cây build của ArduPilot
set(MAVLINK_INCLUDE_DIR "$ENV{HOME}/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0"
    CACHE PATH "Đường dẫn tới thư mục header MAVLink v2.0 C")

if(NOT EXISTS "${MAVLINK_INCLUDE_DIR}/ardupilotmega/mavlink.h")
    message(FATAL_ERROR "Không tìm thấy ${MAVLINK_INCLUDE_DIR}/ardupilotmega/mavlink.h")
endif()
message(STATUS "MAVLink v2.0 headers: ${MAVLINK_INCLUDE_DIR}")

# 3. Thư viện lõi week5_precland_core (thuần Qt + MAVLink + SyntheticTargetGen)
add_library(week5_precland_core STATIC
    include/Types.h
    include/MavlinkNode.h
    src/MavlinkNode.cpp
    include/SyntheticTargetGen.h
    src/SyntheticTargetGen.cpp
    include/PrecLandController.h
    src/PrecLandController.cpp
)

target_include_directories(week5_precland_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_include_directories(week5_precland_core SYSTEM PUBLIC
    "${MAVLINK_INCLUDE_DIR}"
)

target_link_libraries(week5_precland_core PUBLIC
    Qt${QT_VERSION_MAJOR}::Core
    Qt${QT_VERSION_MAJOR}::Network
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(week5_precland_core PRIVATE -Wall -Wextra -Wno-address-of-packed-member)
endif()

# 4. File thực thi chính
add_executable(week5_precland_app src/main.cpp)
target_link_libraries(week5_precland_app PRIVATE week5_precland_core)

# 5. Bài Unit Test tự động cho phép chiếu NED -> BODY_FRD (CTest)
add_executable(test_synthetic_target tests/test_synthetic_target.cpp)
target_link_libraries(test_synthetic_target PRIVATE week5_precland_core)
add_test(NAME SyntheticTargetBodyFRDTest COMMAND test_synthetic_target)
