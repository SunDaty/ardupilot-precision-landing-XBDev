#pragma once

#include <opencv2/core.hpp>

namespace precland {

// Tư thế Camera trong hệ quy chiếu Marker đứng yên {M} (gốc (0,0,0) đặt tại tâm marker).
// Hệ {M}: +X_M = Hướng lên/Bắc của thẻ, +Y_M = Sang phải/Đông của thẻ, +Z_M = Chiều cao/khoảng cách (> 0)
struct CameraInMarkerPose {
    bool valid = false;

    // 4-DoF ổn định (CHỈ dùng Yaw đã lọc, MIỄN NHIỄM với nhảy góc Roll/Pitch của IPPE trên 1 thẻ đơn)
    double xNorthM = 0.0;
    double yEastM = 0.0;
    double zHeightM = 0.0;
    double yawRad = 0.0; // Góc hướng của camera so với thẻ (CW > 0, = -markerYawInCam)
    double yawDeg = 0.0;

    // Nghịch đảo 6-DoF đầy đủ (-R^T * t) để chẩn đoán / so sánh độ nhạy với nhiễu góc Roll/Pitch
    double fullXNorthM = 0.0;
    double fullYEastM = 0.0;
    double fullZHeightM = 0.0;
    double rollDeg = 0.0;
    double pitchDeg = 0.0;
};

// =============================================================================
// Module CameraInMarkerEstimator (thuần OpenCV — tái sử dụng độc lập):
// Chuyển kết quả solvePnP (marker trong camera) sang vị trí & góc quay của
// camera trong hệ tọa độ marker cố định {M}.
// Khuyên dùng trường 4-DoF (xNorthM, yEastM, zHeightM, yawRad) cho điều khiển
// drone để tránh lỗi nhảy ngang (-R^T * t) khi IPPE lật Roll/Pitch ở góc nghiêng.
// =============================================================================
class CameraInMarkerEstimator {
public:
    static double wrapAngleRad(double angleRad);
    static CameraInMarkerPose compute(const cv::Vec3d &rvec, const cv::Vec3d &tvec);
};

// Bộ lọc mượt EMA cho tư thế 4-DoF (x, y, z, yawRad) với nội suy vòng tròn cho góc yaw
class PoseEmaFilter {
public:
    PoseEmaFilter(double posAlpha = 0.25, double yawAlpha = 0.20);

    void setAlphas(double posAlpha, double yawAlpha);
    void reset();
    bool hasValue() const { return m_hasValue; }

    void update(double x, double y, double z, double yawRad,
                double &outX, double &outY, double &outZ, double &outYawRad);

private:
    double m_posAlpha = 0.25;
    double m_yawAlpha = 0.20;
    bool m_hasValue = false;
    double m_x = 0.0;
    double m_y = 0.0;
    double m_z = 0.0;
    double m_yawRad = 0.0;
};

} // namespace precland
