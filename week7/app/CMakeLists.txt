cmake_minimum_required(VERSION 3.16)

project(week7_vision_calib VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)

enable_testing()

# 1. Liên kết Qt 6 (tự tương thích ngược Qt 5.15.3 giống week6/app/CMakeLists.txt)
find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Network)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Network)
message(STATUS "week7_vision_calib sử dụng Qt ${QT_VERSION_MAJOR}.${QT_VERSION_MINOR}.${QT_VERSION_PATCH}")

# 2. Liên kết OpenCV 4 (core, imgproc, calib3d, aruco, videoio, imgcodecs, highgui)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc calib3d aruco videoio imgcodecs highgui)
message(STATUS "OpenCV version: ${OpenCV_VERSION}")

# 3. Liên kết Gazebo Transport 13 & Messages 10 (đọc topic ảnh /downward_camera/image)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
message(STATUS "gz-transport13 & gz-msgs10 đã sẵn sàng")

# 4. Liên kết header-only MAVLink v2.0 C từ cây build của ArduPilot (qua env.sh)
if(DEFINED ENV{MAVLINK_INCLUDE_DIR} AND NOT "$ENV{MAVLINK_INCLUDE_DIR}" STREQUAL "")
    set(_DEFAULT_MAVLINK_DIR "$ENV{MAVLINK_INCLUDE_DIR}")
else()
    set(_DEFAULT_MAVLINK_DIR "$ENV{HOME}/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0")
endif()

set(MAVLINK_INCLUDE_DIR "${_DEFAULT_MAVLINK_DIR}"
    CACHE PATH "Đường dẫn tới thư mục header MAVLink v2.0 C")

if(NOT EXISTS "${MAVLINK_INCLUDE_DIR}/ardupilotmega/mavlink.h")
    message(FATAL_ERROR "Không tìm thấy ${MAVLINK_INCLUDE_DIR}/ardupilotmega/mavlink.h")
endif()
message(STATUS "MAVLink v2.0 headers: ${MAVLINK_INCLUDE_DIR}")

# 5. Thư viện lõi wing_vision_core (Vision + Calib YAML + TF + Camera + MAVLink + FSM)
add_library(wing_vision_core STATIC
    include/Types.h
    include/YamlCalibrationLoader.h
    src/YamlCalibrationLoader.cpp
    include/CalibrationMetrics.h
    src/CalibrationMetrics.cpp
    include/CameraInMarkerEstimator.h
    src/CameraInMarkerEstimator.cpp
    include/YawAlignHelper.h
    src/YawAlignHelper.cpp
    include/WebcamMirrorController.h
    src/WebcamMirrorController.cpp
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

target_include_directories(wing_vision_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_include_directories(wing_vision_core SYSTEM PUBLIC
    "${MAVLINK_INCLUDE_DIR}"
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(wing_vision_core PUBLIC
    Qt${QT_VERSION_MAJOR}::Core
    Qt${QT_VERSION_MAJOR}::Network
    ${OpenCV_LIBS}
    gz-transport13::gz-transport13
    gz-msgs10::gz-msgs10
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(wing_vision_core PRIVATE -Wall -Wextra -Wno-address-of-packed-member)
endif()

# 6. Target 1: Công cụ hiệu chuẩn nội tại webcam (console/OpenCV)
add_executable(webcam_calib_tool
    tools/webcam_calib_tool.cpp
    src/YamlCalibrationLoader.cpp
    src/CalibrationMetrics.cpp
)
target_include_directories(webcam_calib_tool PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_include_directories(webcam_calib_tool SYSTEM PRIVATE
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(webcam_calib_tool PRIVATE ${OpenCV_LIBS})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(webcam_calib_tool PRIVATE -Wall -Wextra)
endif()

# 7. Target 2: Ứng dụng chính kế thừa week6_precland_app (video | gazebo | webcam)
add_executable(wing_vision_app src/main.cpp)
target_link_libraries(wing_vision_app PRIVATE wing_vision_core)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(wing_vision_app PRIVATE -Wall -Wextra -Wno-address-of-packed-member)
endif()

# 8. Target 3: Bài Unit Test tự động (CTest)
add_executable(test_vision_pipeline tests/test_vision_pipeline.cpp)
target_link_libraries(test_vision_pipeline PRIVATE wing_vision_core)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_vision_pipeline PRIVATE -Wall -Wextra -Wno-address-of-packed-member)
endif()
add_test(NAME VisionPipelineTest COMMAND test_vision_pipeline)
