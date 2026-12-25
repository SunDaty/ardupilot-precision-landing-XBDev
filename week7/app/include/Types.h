#pragma once

#include <QString>
#include <cstdint>

namespace precland {

// Mã số Flight Mode chuẩn của ArduCopter
constexpr uint32_t kModeStabilize = 0;
constexpr uint32_t kModeGuided    = 4;
constexpr uint32_t kModeRtl       = 6;
constexpr uint32_t kModeLand      = 9;

// Kiểu lắp đặt camera để quy đổi OpenCV Optical Frame -> MAV_FRAME_BODY_FRD
enum class CameraMount {
    Downward,     // Camera hướng thẳng xuống đất (như Gazebo Tuần 6)
    FrontWebcam   // Webcam laptop đứng đối diện người test
};

// Tọa độ mục tiêu bàn đáp trong hệ trục thân Drone MAV_FRAME_BODY_FRD (12):
// +X: Phía trước mũi (Forward), +Y: Bên cánh phải (Right), +Z: Hướng xuống đáy (Down)
struct TargetBodyFRD {
    bool valid = false;
    float xFwdM = 0.0f;
    float yRightM = 0.0f;
    float zDownM = 0.0f;
    float distanceM = 0.0f; // Bắt buộc > 0 khi position_valid = 1 trong ArduPilot
    uint64_t timestampUsec = 0;

    // Góc xoay Roll/Pitch/Yaw (độ) của mục tiêu trong hệ BODY_FRD (ZYX Euler)
    bool hasOrientation = false;
    float rollDeg = 0.0f;
    float pitchDeg = 0.0f;
    float yawDeg = 0.0f;
};

// Trạng thái Telemetry tổng hợp của Drone từ SITL
struct VehicleTelemetry {
    bool hasAutopilot = false;
    uint8_t sysId = 0;
    uint8_t compId = 0;

    uint32_t customMode = 0;
    bool isArmed = false;

    uint8_t gpsFixType = 0;
    uint8_t gpsSatellites = 0;
    bool ekfHorizAbs = false;

    bool hasLocalPos = false;
    float northM = 0.0f;
    float eastM = 0.0f;
    float downM = 0.0f; // Alt = -downM
    float vnMps = 0.0f;
    float veMps = 0.0f;
    float vdMps = 0.0f;

    bool hasAttitude = false;
    float rollRad = 0.0f;
    float pitchRad = 0.0f;
    float yawRad = 0.0f;

    bool hasRangefinder = false;
    float rangefinderM = 0.0f;
};

// Cấu hình chạy một kịch bản cho wing_vision_app (kế thừa RunConfig Tuần 6 + Webcam)
struct RunConfig {
    QString mode = "gazebo"; // "video" | "gazebo" | "webcam"
    QString caseName = "wing_case";
    quint16 listenPort = 14551;

    float takeoffAltM = 5.0f;

    // Vị trí Drone bay tới trước khi chuyển sang LAND (hệ LOCAL_NED tính từ gốc Home)
    float startNorthM = -1.8f;
    float startEastM = 1.5f;

    // Vị trí tâm bàn đáp trong hệ LOCAL_NED (mặc định đặt tại gốc Home (0, 0, 0))
    float padNorthM = 0.0f;
    float padEastM = 0.0f;

    // Nếu > 0: Tự động CẮT luồng LANDING_TARGET khi độ cao Drone giảm xuống <= cutTargetAltM
    float cutTargetAltM = -1.0f;

    // Nếu >= 0: Gửi MAVLink PARAM_SET ghi đè PLND_STRICT (0, 1 hoặc 2) trước khi bay
    int plndStrictOverride = -1;

    // Cấu hình Vision / Camera / Webcam
    int camIndex = 0;
    QString calibYamlPath; // --calib <path/to/webcam_calib.yaml>
    QString visionConfigPath = "/home/nxd/INTERN_TERM/week7/config/camera_and_tag.yaml";
    bool hasVisionConfigOverride = false;

    QString dictOverride; // --dict <aruco_6x6_50|aruco_4x4_50|apriltag_36h11>
    bool hasTargetIdOverride = false;
    int targetIdOverride = 10;
    bool hasMarkerSizeOverride = false;
    float markerSizeOverrideM = 0.12f;
    QString refineOverride; // --refine <none|subpix|contour|apriltag>
    QString mountOverride;  // --mount <downward|front_webcam>

    bool visionOnly = false;
    bool mirrorPreview = false;
    float refDistM = -1.0f; // > 0: Khoảng cách thước dây tham chiếu để tính sai số % trực tiếp trên màn hình

    // Chế độ điều khiển Gazebo:
    //  - "precland"      (Phương án A): Tự hành vòng kín + tùy chọn --align-yaw trước khi LAND
    //  - "webcam_mirror" (Phương án B1): Webcam thật soi ArUco đứng yên -> điều khiển vị trí drone Gazebo
    QString controlMode = "precland";
    bool alignYaw = false;
    float yawToleranceDeg = 3.0f;
    double yawAlignTimeoutSec = 12.0;

    float mirrorXyScale = 5.0f;
    float mirrorZScale = 3.0f;
    float mirrorRefCamZM = 0.70f;
    float mirrorMinAltM = 1.5f;
    float mirrorMaxAltM = 8.0f;
    float mirrorMaxRadiusM = 6.0f;

    QString videoFilePath;
    QString saveSnapshotPath;
    bool saveVideo = false; // Chỉ ghi video .avi vào week7/logs/ khi bật cờ --save
    bool headless = true;

    double heartbeatTimeoutSec = 5.0;
    double stageTimeoutSec = 150.0;

    QString logFilePath;
    QString csvSummaryPath;
};

} // namespace precland
