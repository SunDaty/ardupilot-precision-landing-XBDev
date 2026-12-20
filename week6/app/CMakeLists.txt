cmake_minimum_required(VERSION 3.16)

project(week6_precland_vision VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)

enable_testing()

# 1. Liên kết Qt 6 (tự tương thích ngược Qt 5 hiện có trên máy)
find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Network)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Network)
message(STATUS "week6_precland_vision sử dụng Qt ${QT_VERSION_MAJOR}.${QT_VERSION_MINOR}.${QT_VERSION_PATCH}")

# 2. Liên kết OpenCV 4 (core, imgproc, calib3d, aruco, videoio, highgui)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc calib3d aruco videoio imgcodecs highgui)
message(STATUS "OpenCV version: ${OpenCV_VERSION}")

# 3. Liên kết Gazebo Transport 13 & Messages 10 (đọc topic ảnh /downward_camera/image)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
message(STATUS "gz-transport13 & gz-msgs10 đã sẵn sàng")

# 4. Liên kết header-only MAVLink v2.0 C từ cây build của ArduPilot
set(MAVLINK_INCLUDE_DIR "$ENV{HOME}/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0"
    CACHE PATH "Đường dẫn tới thư mục header MAVLink v2.0 C")

if(NOT EXISTS "${MAVLINK_INCLUDE_DIR}/ardupilotmega/mavlink.h")
    message(FATAL_ERROR "Không tìm thấy ${MAVLINK_INCLUDE_DIR}/ardupilotmega/mavlink.h")
endif()
message(STATUS "MAVLink v2.0 headers: ${MAVLINK_INCLUDE_DIR}")

# 5. Thư viện lõi week6_precland_core (Vision + TF + Camera + MAVLink + FSM)
add_library(week6_precland_core STATIC
    include/Types.h
    include/MavlinkNode.h
    src/MavlinkNode.cpp
    include/FrameTransformer.h
    src/FrameTransformer.cpp
    include/TagPoseEstimator.h
    src/TagPoseEstimator.cpp
    include/ICameraSource.h
    src/CameraSources.cpp
    include/PrecLandController.h
    src/PrecLandController.cpp
)

target_include_directories(week6_precland_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_include_directories(week6_precland_core SYSTEM PUBLIC
    "${MAVLINK_INCLUDE_DIR}"
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(week6_precland_core PUBLIC
    Qt${QT_VERSION_MAJOR}::Core
    Qt${QT_VERSION_MAJOR}::Network
    ${OpenCV_LIBS}
    gz-transport13::gz-transport13
    gz-msgs10::gz-msgs10
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(week6_precland_core PRIVATE -Wall -Wextra -Wno-address-of-packed-member)
endif()

# 6. File thực thi chính
add_executable(week6_precland_app src/main.cpp)
target_link_libraries(week6_precland_app PRIVATE week6_precland_core)

# 7. Công cụ sinh texture AprilTag 36h11 & video kiểm thử mẫu
add_executable(generate_precland_assets tools/generate_precland_assets.cpp)
target_include_directories(generate_precland_assets SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(generate_precland_assets PRIVATE ${OpenCV_LIBS})

# 8. Bài Unit Test tự động cho Vision Pipeline (CTest)
add_executable(test_vision_pipeline tests/test_vision_pipeline.cpp)
target_link_libraries(test_vision_pipeline PRIVATE week6_precland_core)
add_test(NAME VisionPipelineTest COMMAND test_vision_pipeline)
