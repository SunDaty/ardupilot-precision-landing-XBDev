#include "YawAlignHelper.h"
#include "CameraInMarkerEstimator.h"

#include <algorithm>
#include <cmath>

namespace precland {

namespace {
constexpr double kRadToDeg = 57.295779513082320876;
} // namespace

YawAlignHelper::YawAlignHelper(const YawAlignConfig &cfg)
    : m_cfg(cfg) {
    m_cfg.emaAlpha = std::clamp(m_cfg.emaAlpha, 0.01, 1.0);
    m_cfg.toleranceDeg = std::max(0.5, m_cfg.toleranceDeg);
    m_cfg.requiredStableTicks = std::max(1, m_cfg.requiredStableTicks);
}

void YawAlignHelper::configure(const YawAlignConfig &cfg) {
    m_cfg = cfg;
    m_cfg.emaAlpha = std::clamp(m_cfg.emaAlpha, 0.01, 1.0);
    m_cfg.toleranceDeg = std::max(0.5, m_cfg.toleranceDeg);
    m_cfg.requiredStableTicks = std::max(1, m_cfg.requiredStableTicks);
}

void YawAlignHelper::reset() {
    m_status = YawAlignStatus{};
    m_hasFilter = false;
    m_filteredYawRad = 0.0;
}

YawAlignStatus YawAlignHelper::update(const TagDetectionResult &det, double currentDroneYawRad) {
    const bool reprojOk = (det.reprojErrorPx < 0.0) || (det.reprojErrorPx <= m_cfg.maxReprojPx);
    if (!det.detected || !det.orientationFrd.valid || !reprojOk || !std::isfinite(currentDroneYawRad)) {
        // Giữ targetDroneYawRad cũ nếu đã từng đo, nhưng reset bộ đếm ổn định
        m_status.stableTicks = 0;
        m_status.aligned = false;
        return m_status;
    }

    const double measYawRad = CameraInMarkerEstimator::wrapAngleRad(det.orientationFrd.yawRad);
    if (!m_hasFilter) {
        m_filteredYawRad = measYawRad;
        m_hasFilter = true;
    } else {
        const double delta = CameraInMarkerEstimator::wrapAngleRad(measYawRad - m_filteredYawRad);
        m_filteredYawRad = CameraInMarkerEstimator::wrapAngleRad(m_filteredYawRad + m_cfg.emaAlpha * delta);
    }

    m_status.hasMeasurement = true;
    m_status.filteredMarkerYawDeg = m_filteredYawRad * kRadToDeg;
    m_status.targetDroneYawRad = CameraInMarkerEstimator::wrapAngleRad(currentDroneYawRad + m_filteredYawRad);

    if (std::fabs(m_status.filteredMarkerYawDeg) <= m_cfg.toleranceDeg) {
        ++m_status.stableTicks;
    } else {
        m_status.stableTicks = 0;
    }
    m_status.aligned = (m_status.stableTicks >= m_cfg.requiredStableTicks);
    return m_status;
}

} // namespace precland
