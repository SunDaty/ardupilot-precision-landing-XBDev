#pragma once

#include "TagPoseEstimator.h"

namespace precland {

struct YawAlignConfig {
    double maxReprojPx = 1.2;    // Cổng lọc sai số tái chiếu PnP trước khi dùng góc Yaw
    double emaAlpha = 0.25;      // Hệ số làm mượt EMA góc Yaw (vòng tròn)
    double toleranceDeg = 3.0;   // Ngưỡng coi là đã căn thẳng hướng (|yaw_err| <= tol)
    int requiredStableTicks = 10;
};

struct YawAlignStatus {
    bool hasMeasurement = false;
    bool aligned = false;
    double filteredMarkerYawDeg = 0.0;
    double targetDroneYawRad = 0.0;
    int stableTicks = 0;
};

// =============================================================================
// Module YawAlignHelper (Phương án A — Căn hướng Yaw vòng kín trước khi LAND):
// Dùng camera hướng xuống trong Gazebo/Drone thật, chỉ lấy góc Yaw đã qua
// reproj gate + lọc EMA (bỏ qua Roll/Pitch từ IPPE để EKF/IMU lo phần cân bằng).
// =============================================================================
class YawAlignHelper {
public:
    explicit YawAlignHelper(const YawAlignConfig &cfg = YawAlignConfig{});

    void configure(const YawAlignConfig &cfg);
    void reset();

    YawAlignStatus update(const TagDetectionResult &det, double currentDroneYawRad);
    const YawAlignStatus &status() const { return m_status; }

private:
    YawAlignConfig m_cfg;
    YawAlignStatus m_status;
    bool m_hasFilter = false;
    double m_filteredYawRad = 0.0;
};

} // namespace precland
