#pragma once

#include <QString>
#include <cstdint>

namespace precland {

// Mã số Flight Mode chuẩn của ArduCopter
constexpr uint32_t kModeStabilize = 0;
constexpr uint32_t kModeGuided    = 4;
constexpr uint32_t kModeRtl       = 6;
constexpr uint32_t kModeLand      = 9;

// Tọa độ mục tiêu bàn đáp trong hệ trục thân Drone MAV_FRAME_BODY_FRD (12):
// +X: Phía trước mũi (Forward), +Y: Bên cánh phải (Right), +Z: Hướng xuống đáy (Down)
struct TargetBodyFRD {
    bool valid = false;
    float xFwdM = 0.0f;
    float yRightM = 0.0f;
    float zDownM = 0.0f;
    float distanceM = 0.0f; // Bắt buộc > 0 khi position_valid = 1 trong ArduPilot
    uint64_t timestampUsec = 0;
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

// Cấu hình chạy một kịch bản kiểm thử Precision Landing Tuần 6 (OpenCV + Gazebo)
struct RunConfig {
    QString mode = "gazebo"; // "video" | "gazebo"
    QString caseName = "default_case";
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

    // Độ cao khóa góc Yaw theo AprilTag trong GUIDED:
    //   < 0: Tắt khóa Yaw
    //   = 0: Khóa ngay tại độ cao xuất phát trước khi vào LAND
    //   > 0: Hạ xuống <= yawAlignAltM rồi chuyển/giữ GUIDED để xoay mũi khớp tag trước khi vào LAND
    float yawAlignAltM = -1.0f;

    // Cấu hình Vision / Camera
    QString visionConfigPath = "/home/nxd/INTERN_TERM/week6/config/camera_and_tag.yaml";
    QString videoFilePath;
    QString saveSnapshotPath;
    bool headless = true;

    double heartbeatTimeoutSec = 5.0;
    double stageTimeoutSec = 150.0;

    QString logFilePath;
    QString csvSummaryPath;
};

} // namespace precland
