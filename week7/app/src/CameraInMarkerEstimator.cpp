#include "CameraInMarkerEstimator.h"
#include "CalibrationMetrics.h"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>

namespace precland {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

bool isFiniteVec3(const cv::Vec3d &v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}
} // namespace

double CameraInMarkerEstimator::wrapAngleRad(double angleRad) {
    if (!std::isfinite(angleRad)) {
        return 0.0;
    }
    double a = std::fmod(angleRad + kPi, 2.0 * kPi);
    if (a < 0.0) {
        a += 2.0 * kPi;
    }
    return a - kPi;
}

CameraInMarkerPose CameraInMarkerEstimator::compute(const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
    CameraInMarkerPose out;
    if (!isFiniteVec3(rvec) || !isFiniteVec3(tvec) || tvec[2] <= 0.0) {
        return out;
    }

    const EulerAngles markerEuler = CalibrationMetrics::markerRvecToBodyFRDEuler(rvec);
    if (!markerEuler.valid) {
        return out;
    }

    // Vector từ camera tới marker trong hệ BODY_FRD gắn vào camera
    const double xFwd = -tvec[1];
    const double yRight = tvec[0];
    const double zDown = tvec[2];

    // Góc hướng của camera so với marker (CW > 0)
    const double camYawRad = wrapAngleRad(-markerEuler.yawRad);
    const double c = std::cos(camYawRad);
    const double s = std::sin(camYawRad);

    // Nghịch đảo 4-DoF ổn định (bỏ qua Roll/Pitch dễ bị IPPE nhảy lưỡng nghĩa):
    // p_cam_in_mark = -R_z(camYaw) * [xFwd, yRight]^T
    out.xNorthM = c * (-xFwd) - s * (-yRight);
    out.yEastM = s * (-xFwd) + c * (-yRight);
    out.zHeightM = zDown;
    out.yawRad = camYawRad;
    out.yawDeg = camYawRad * kRadToDeg;

    // Nghịch đảo 6-DoF đầy đủ (-R^T * v) phục vụ chẩn đoán / so sánh
    cv::Mat R_c_t;
    cv::Rodrigues(rvec, R_c_t);
    static const cv::Mat R_b_c = (cv::Mat_<double>(3, 3) <<
        0.0, -1.0, 0.0,
        1.0,  0.0, 0.0,
        0.0,  0.0, 1.0);
    static const cv::Mat R_tfrd_t = (cv::Mat_<double>(3, 3) <<
        0.0, 1.0,  0.0,
        1.0, 0.0,  0.0,
        0.0, 0.0, -1.0);

    const cv::Mat R_b_tfrd = R_b_c * R_c_t * R_tfrd_t.t();
    const cv::Mat R_tfrd_b = R_b_tfrd.t();
    const cv::Mat vFrd = (cv::Mat_<double>(3, 1) << xFwd, yRight, zDown);
    const cv::Mat pFull = -R_tfrd_b * vFrd;

    const EulerAngles camEulerFull = CalibrationMetrics::rotationMatrixToEulerZYX(R_tfrd_b);
    out.fullXNorthM = pFull.at<double>(0, 0);
    out.fullYEastM = pFull.at<double>(1, 0);
    out.fullZHeightM = -pFull.at<double>(2, 0);
    if (camEulerFull.valid) {
        out.rollDeg = camEulerFull.rollDeg;
        out.pitchDeg = camEulerFull.pitchDeg;
    }

    out.valid = std::isfinite(out.xNorthM) &&
                std::isfinite(out.yEastM) &&
                std::isfinite(out.zHeightM) &&
                std::isfinite(out.yawRad) &&
                out.zHeightM > 0.0;
    return out;
}

PoseEmaFilter::PoseEmaFilter(double posAlpha, double yawAlpha) {
    setAlphas(posAlpha, yawAlpha);
}

void PoseEmaFilter::setAlphas(double posAlpha, double yawAlpha) {
    m_posAlpha = std::clamp(posAlpha, 0.01, 1.0);
    m_yawAlpha = std::clamp(yawAlpha, 0.01, 1.0);
}

void PoseEmaFilter::reset() {
    m_hasValue = false;
    m_x = 0.0;
    m_y = 0.0;
    m_z = 0.0;
    m_yawRad = 0.0;
}

void PoseEmaFilter::update(double x, double y, double z, double yawRad,
                           double &outX, double &outY, double &outZ, double &outYawRad) {
    const double wrappedYaw = CameraInMarkerEstimator::wrapAngleRad(yawRad);
    if (!m_hasValue) {
        m_x = x;
        m_y = y;
        m_z = z;
        m_yawRad = wrappedYaw;
        m_hasValue = true;
    } else {
        m_x += m_posAlpha * (x - m_x);
        m_y += m_posAlpha * (y - m_y);
        m_z += m_posAlpha * (z - m_z);
        const double dYaw = CameraInMarkerEstimator::wrapAngleRad(wrappedYaw - m_yawRad);
        m_yawRad = CameraInMarkerEstimator::wrapAngleRad(m_yawRad + m_yawAlpha * dYaw);
    }
    outX = m_x;
    outY = m_y;
    outZ = m_z;
    outYawRad = m_yawRad;
}

} // namespace precland
