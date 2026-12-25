#include "WebcamMirrorController.h"

#include <algorithm>
#include <cmath>

namespace precland {

namespace {
constexpr double kDegToRad = 0.01745329251994329577;

double applyDeadband(double value, double threshold) {
    if (std::fabs(value) <= threshold) {
        return 0.0;
    }
    return value;
}
} // namespace

WebcamMirrorController::WebcamMirrorController(const WebcamMirrorConfig &cfg)
    : m_cfg(cfg),
      m_filter(cfg.emaPosAlpha, cfg.emaYawAlpha) {
    reset();
}

void WebcamMirrorController::configure(const WebcamMirrorConfig &cfg) {
    m_cfg = cfg;
    m_cfg.minAltM = std::max(0.5, m_cfg.minAltM);
    m_cfg.maxAltM = std::max(m_cfg.minAltM, m_cfg.maxAltM);
    m_cfg.baseAltM = std::clamp(m_cfg.baseAltM, m_cfg.minAltM, m_cfg.maxAltM);
    m_cfg.maxRadiusM = std::max(0.5, m_cfg.maxRadiusM);
    m_filter.setAlphas(m_cfg.emaPosAlpha, m_cfg.emaYawAlpha);
    reset();
}

void WebcamMirrorController::reset() {
    m_filter.reset();
    setHomeHover();
}

void WebcamMirrorController::setHomeHover() {
    m_filter.reset();
    m_lastSetpoint = MirrorSetpointNed{};
    m_lastSetpoint.valid = true;
    m_lastSetpoint.holdingLastPose = true;
    m_lastSetpoint.northM = 0.0f;
    m_lastSetpoint.eastM = 0.0f;
    m_lastSetpoint.downM = -static_cast<float>(m_cfg.baseAltM);
    m_lastSetpoint.yawRad = 0.0f;
}

MirrorSetpointNed WebcamMirrorController::update(const TagDetectionResult &det) {
    const bool reprojOk = (det.reprojErrorPx < 0.0) || (det.reprojErrorPx <= m_cfg.maxReprojPx);
    if (!det.detected || !det.targetFrd.valid || !reprojOk) {
        m_lastSetpoint.holdingLastPose = true;
        return m_lastSetpoint;
    }

    const CameraInMarkerPose camPose = CameraInMarkerEstimator::compute(det.rvec, det.tvec);
    if (!camPose.valid) {
        m_lastSetpoint.holdingLastPose = true;
        return m_lastSetpoint;
    }

    const double dx = applyDeadband(camPose.xNorthM, m_cfg.deadbandXY_m);
    const double dy = applyDeadband(camPose.yEastM, m_cfg.deadbandXY_m);
    const double dz = applyDeadband(camPose.zHeightM - m_cfg.refCamZ_m, m_cfg.deadbandZ_m);
    const double dyawDeg = m_cfg.enableYaw ? applyDeadband(camPose.yawDeg, m_cfg.deadbandYawDeg) : 0.0;

    double targetN = dx * m_cfg.xyScale;
    double targetE = dy * m_cfg.xyScale;
    double targetAlt = std::clamp(m_cfg.baseAltM + dz * m_cfg.zScale, m_cfg.minAltM, m_cfg.maxAltM);
    const double targetYaw = m_cfg.enableYaw
                                 ? CameraInMarkerEstimator::wrapAngleRad(dyawDeg * kDegToRad)
                                 : 0.0;

    // Geofence bán kính ngang trước khi lọc
    const double r = std::hypot(targetN, targetE);
    if (r > m_cfg.maxRadiusM && r > 1e-6) {
        const double scale = m_cfg.maxRadiusM / r;
        targetN *= scale;
        targetE *= scale;
    }

    // Lọc mượt EMA + kẹp an toàn lại sau khi lọc
    double filtN = 0.0;
    double filtE = 0.0;
    double filtAlt = m_cfg.baseAltM;
    double filtYaw = 0.0;
    m_filter.update(targetN, targetE, targetAlt, targetYaw, filtN, filtE, filtAlt, filtYaw);

    filtAlt = std::clamp(filtAlt, m_cfg.minAltM, m_cfg.maxAltM);
    const double rf = std::hypot(filtN, filtE);
    if (rf > m_cfg.maxRadiusM && rf > 1e-6) {
        const double scale = m_cfg.maxRadiusM / rf;
        filtN *= scale;
        filtE *= scale;
    }

    m_lastSetpoint.valid = true;
    m_lastSetpoint.holdingLastPose = false;
    m_lastSetpoint.northM = static_cast<float>(filtN);
    m_lastSetpoint.eastM = static_cast<float>(filtE);
    m_lastSetpoint.downM = -static_cast<float>(filtAlt);
    m_lastSetpoint.yawRad = static_cast<float>(filtYaw);
    m_lastSetpoint.camInMarker = camPose;
    return m_lastSetpoint;
}

} // namespace precland
