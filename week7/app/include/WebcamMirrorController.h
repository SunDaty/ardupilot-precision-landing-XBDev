#pragma once

#include "CameraInMarkerEstimator.h"
#include "TagPoseEstimator.h"

namespace precland {

struct WebcamMirrorConfig {
    // Hằng số tỉ lệ cố định (chỉnh trực tiếp tại đây rồi build lại nếu muốn đổi độ nhạy Mirror --B)
    double xyScale = 5.0;        // Hệ số phóng đại dịch chuyển ngang: 0.20m cam -> 1.0m Gazebo
    double zScale = 3.0;         // Hệ số phóng đại chiều cao theo khoảng cách cam -> marker
    double refCamZ_m = 0.70;     // Khoảng cách tham chiếu tương ứng với baseAltM
    double baseAltM = 3.0;       // Độ cao bay mặc định khi cam ở refCamZ_m
    double minAltM = 1.5;        // Giới hạn độ cao thấp nhất (geofence)
    double maxAltM = 8.0;        // Giới hạn độ cao cao nhất (geofence)
    double maxRadiusM = 6.0;     // Bán kính ngang tối đa quanh gốc Home (geofence)
    double deadbandXY_m = 0.03;  // Vùng chết vị trí XY (m, trong không gian camera)
    double deadbandZ_m = 0.03;   // Vùng chết khoảng cách Z (m, trong không gian camera)
    double deadbandYawDeg = 2.0; // Vùng chết góc Yaw (deg)
    double maxReprojPx = 1.5;    // Bỏ qua frame nếu sai số tái chiếu PnP > ngưỡng này
    double emaPosAlpha = 0.25;
    double emaYawAlpha = 0.20;
    bool enableYaw = true;
};

struct MirrorSetpointNed {
    bool valid = false;
    bool holdingLastPose = false;
    float northM = 0.0f;
    float eastM = 0.0f;
    float downM = -3.0f;
    float yawRad = 0.0f;
    CameraInMarkerPose camInMarker{};
};

// =============================================================================
// Module WebcamMirrorController (Phương án B1 — Digital Twin Position Mirroring):
// Coi tấm ArUco đứng yên làm gốc (0, 0, 0), tính tư thế 4-DoF của camera so với
// marker (ổn định, không nhảy Roll/Pitch IPPE), nhân hệ số tỉ lệ + deadband +
// lọc mượt EMA + geofence an toàn để phát setpoint vị trí LOCAL_NED cho drone.
// Khi mất thẻ hoặc reproj cao: GIỮ VỊ TRÍ HOVER AN TOÀN CUỐI (holdingLastPose).
// =============================================================================
class WebcamMirrorController {
public:
    explicit WebcamMirrorController(const WebcamMirrorConfig &cfg = WebcamMirrorConfig{});

    void configure(const WebcamMirrorConfig &cfg);
    void reset();
    void setHomeHover();

    MirrorSetpointNed update(const TagDetectionResult &det);
    const MirrorSetpointNed &lastSetpoint() const { return m_lastSetpoint; }
    const WebcamMirrorConfig &config() const { return m_cfg; }

private:
    WebcamMirrorConfig m_cfg;
    PoseEmaFilter m_filter;
    MirrorSetpointNed m_lastSetpoint;
};

} // namespace precland
