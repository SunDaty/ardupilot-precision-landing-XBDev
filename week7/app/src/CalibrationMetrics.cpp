#include "CalibrationMetrics.h"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>

namespace precland {

namespace {
constexpr double kRadToDeg = 57.295779513082320876;

void updateVerdict(CalibrationQualityReport &report) {
    const bool anyCorePoor =
        (report.rmsGrade == "POOR") ||
        (report.meanViewGrade == "POOR") ||
        (report.aspectGrade == "POOR") ||
        (report.centerGrade == "POOR") ||
        (report.distortionGrade == "POOR") ||
        (report.rmsErrorPx >= 0.5);

    if (anyCorePoor || !report.aspectOk || !report.principalPointOk || !report.distortionOk) {
        report.verdict = "POOR";
        return;
    }

    auto isExcOrGood = [](const std::string &g) {
        return g == "EXCELLENT" || g == "GOOD" || g == "N/A";
    };

    const bool allExcOrGood =
        isExcOrGood(report.rmsGrade) &&
        isExcOrGood(report.meanViewGrade) &&
        isExcOrGood(report.maxViewGrade) &&
        isExcOrGood(report.maxCornerGrade) &&
        isExcOrGood(report.aspectGrade) &&
        isExcOrGood(report.centerGrade) &&
        isExcOrGood(report.distortionGrade) &&
        isExcOrGood(report.coverageGrade);

    if (report.rmsGrade == "EXCELLENT" && allExcOrGood && !report.k3HighWarning) {
        report.verdict = "EXCELLENT";
    } else if ((report.rmsGrade == "EXCELLENT" || report.rmsGrade == "GOOD") &&
               !report.k3HighWarning &&
               report.meanViewGrade != "ACCEPTABLE") {
        report.verdict = "GOOD";
    } else {
        report.verdict = "ACCEPTABLE";
    }
}
} // namespace

std::string CalibrationMetrics::gradeLessIsBetter(
    double val,
    double excMax,
    double goodMax,
    double accMax) {
    if (!std::isfinite(val) || val < 0.0) {
        return "N/A";
    }
    if (val < excMax) return "EXCELLENT";
    if (val < goodMax) return "GOOD";
    if (val < accMax) return "ACCEPTABLE";
    return "POOR";
}

double CalibrationMetrics::computeFrameReprojError(
    const std::vector<cv::Point3f> &objPts,
    const std::vector<cv::Point2f> &imgPts,
    cv::InputArray rvec,
    cv::InputArray tvec,
    const cv::Mat &cameraMatrix,
    const cv::Mat &distCoeffs,
    double *outMaxCornerErrPx,
    std::vector<cv::Point2f> *outProjectedPts) {
    if (objPts.empty() || objPts.size() != imgPts.size() ||
        cameraMatrix.empty() || cameraMatrix.rows != 3 || cameraMatrix.cols != 3) {
        if (outMaxCornerErrPx) *outMaxCornerErrPx = -1.0;
        return -1.0;
    }

    std::vector<cv::Point2f> projected;
    try {
        cv::projectPoints(objPts, rvec, tvec, cameraMatrix, distCoeffs, projected);
    } catch (const cv::Exception &) {
        if (outMaxCornerErrPx) *outMaxCornerErrPx = -1.0;
        return -1.0;
    }

    if (projected.size() != imgPts.size()) {
        if (outMaxCornerErrPx) *outMaxCornerErrPx = -1.0;
        return -1.0;
    }

    double sumSq = 0.0;
    double maxErr = 0.0;
    for (size_t i = 0; i < imgPts.size(); ++i) {
        const double dx = static_cast<double>(imgPts[i].x - projected[i].x);
        const double dy = static_cast<double>(imgPts[i].y - projected[i].y);
        const double errSq = dx * dx + dy * dy;
        if (!std::isfinite(errSq)) {
            if (outMaxCornerErrPx) *outMaxCornerErrPx = -1.0;
            return -1.0;
        }
        sumSq += errSq;
        const double err = std::sqrt(errSq);
        if (err > maxErr) {
            maxErr = err;
        }
    }

    if (outMaxCornerErrPx) *outMaxCornerErrPx = maxErr;
    if (outProjectedPts) *outProjectedPts = std::move(projected);

    const double rmse = std::sqrt(sumSq / static_cast<double>(imgPts.size()));
    return std::isfinite(rmse) ? rmse : -1.0;
}

CalibrationQualityReport CalibrationMetrics::evaluateIntrinsics(const CameraCalibration &calib) {
    CalibrationQualityReport report;
    report.rmsErrorPx = calib.reprojectionError;

    if (calib.cameraMatrix.empty() || calib.cameraMatrix.rows != 3 || calib.cameraMatrix.cols != 3 ||
        calib.imageWidth <= 0 || calib.imageHeight <= 0) {
        report.verdict = "POOR";
        return report;
    }

    cv::Mat k64;
    calib.cameraMatrix.convertTo(k64, CV_64F);
    report.fx = k64.at<double>(0, 0);
    report.fy = k64.at<double>(1, 1);
    report.cx = k64.at<double>(0, 2);
    report.cy = k64.at<double>(1, 2);

    const double maxF = std::max(report.fx, report.fy);
    if (report.fx > 0.0 && report.fy > 0.0 && maxF > 0.0) {
        report.aspectDiffPct = 100.0 * std::fabs(report.fx - report.fy) / maxF;
        report.hfovDeg = 2.0 * std::atan(static_cast<double>(calib.imageWidth) / (2.0 * report.fx)) * kRadToDeg;
        report.vfovDeg = 2.0 * std::atan(static_cast<double>(calib.imageHeight) / (2.0 * report.fy)) * kRadToDeg;
        report.aspectOk = report.aspectDiffPct < 2.0;
        report.aspectGrade = gradeLessIsBetter(report.aspectDiffPct, 0.5, 1.0, 2.0);
    } else {
        report.aspectOk = false;
        report.aspectGrade = "POOR";
    }

    report.cxOffsetPx = report.cx - 0.5 * static_cast<double>(calib.imageWidth);
    report.cyOffsetPx = report.cy - 0.5 * static_cast<double>(calib.imageHeight);
    report.cxOffsetPct = 100.0 * std::fabs(report.cxOffsetPx) / static_cast<double>(calib.imageWidth);
    report.cyOffsetPct = 100.0 * std::fabs(report.cyOffsetPx) / static_cast<double>(calib.imageHeight);
    report.maxCenterOffsetPct = std::max(report.cxOffsetPct, report.cyOffsetPct);
    report.principalPointOk = report.maxCenterOffsetPct <= 12.0;
    report.centerGrade = gradeLessIsBetter(report.maxCenterOffsetPct, 3.0, 6.0, 12.0);

    if (!calib.distCoeffs.empty()) {
        cv::Mat dTmp;
        calib.distCoeffs.convertTo(dTmp, CV_64F);
        if (!dTmp.isContinuous()) {
            dTmp = dTmp.clone();
        }
        cv::Mat dRow = dTmp.reshape(1, 1);
        if (dRow.cols >= 1) report.k1 = dRow.at<double>(0, 0);
        if (dRow.cols >= 2) report.k2 = dRow.at<double>(0, 1);
        if (dRow.cols >= 3) report.p1 = dRow.at<double>(0, 2);
        if (dRow.cols >= 4) report.p2 = dRow.at<double>(0, 3);
        if (dRow.cols >= 5) report.k3 = dRow.at<double>(0, 4);
    }

    report.maxTangential = std::max(std::fabs(report.p1), std::fabs(report.p2));
    const double absK3 = std::fabs(report.k3);
    report.k3HighWarning = absK3 >= 0.5;
    report.distortionOk = (report.maxTangential < 0.05) && (absK3 < 1.0);
    if (report.maxTangential >= 0.05 || absK3 >= 1.0) {
        report.distortionGrade = "POOR";
    } else if (report.maxTangential >= 0.01 || absK3 >= 0.5) {
        report.distortionGrade = "ACCEPTABLE";
    } else if (report.maxTangential >= 0.005 || absK3 >= 0.2) {
        report.distortionGrade = "GOOD";
    } else {
        report.distortionGrade = "EXCELLENT";
    }

    report.rmsOk = (report.rmsErrorPx >= 0.0 && report.rmsErrorPx < 0.5);
    report.rmsGrade = gradeLessIsBetter(report.rmsErrorPx, 0.25, 0.35, 0.50);
    updateVerdict(report);
    return report;
}

void CalibrationMetrics::evaluateReprojection(
    const std::vector<std::vector<cv::Point3f>> &objectPoints,
    const std::vector<std::vector<cv::Point2f>> &imagePoints,
    const std::vector<cv::Mat> &rvecs,
    const std::vector<cv::Mat> &tvecs,
    const cv::Mat &cameraMatrix,
    const cv::Mat &distCoeffs,
    CalibrationQualityReport &report) {
    report.perViewRmsPx.clear();
    report.meanViewErrorPx = -1.0;
    report.maxViewErrorPx = -1.0;
    report.maxCornerErrorPx = -1.0;
    report.worstViewIndex = -1;

    const size_t nViews = std::min({objectPoints.size(), imagePoints.size(), rvecs.size(), tvecs.size()});
    if (nViews == 0) {
        updateVerdict(report);
        return;
    }

    double totalSq = 0.0;
    size_t totalPts = 0;
    double sumViewRms = 0.0;
    double maxViewRms = -1.0;
    double maxCornerErr = -1.0;
    int worstIdx = -1;
    size_t validViews = 0;

    report.perViewRmsPx.reserve(nViews);
    for (size_t i = 0; i < nViews; ++i) {
        double viewMaxCorner = -1.0;
        const double viewRms = computeFrameReprojError(
            objectPoints[i],
            imagePoints[i],
            rvecs[i],
            tvecs[i],
            cameraMatrix,
            distCoeffs,
            &viewMaxCorner);
        report.perViewRmsPx.push_back(viewRms);
        if (viewRms >= 0.0) {
            const size_t nPts = objectPoints[i].size();
            totalSq += viewRms * viewRms * static_cast<double>(nPts);
            totalPts += nPts;
            sumViewRms += viewRms;
            ++validViews;
            if (viewRms > maxViewRms) {
                maxViewRms = viewRms;
                worstIdx = static_cast<int>(i);
            }
            if (viewMaxCorner > maxCornerErr) {
                maxCornerErr = viewMaxCorner;
            }
        }
    }

    if (validViews > 0 && totalPts > 0) {
        report.rmsErrorPx = std::sqrt(totalSq / static_cast<double>(totalPts));
        report.meanViewErrorPx = sumViewRms / static_cast<double>(validViews);
        report.maxViewErrorPx = maxViewRms;
        report.maxCornerErrorPx = maxCornerErr;
        report.worstViewIndex = worstIdx;
        report.sampleCount = static_cast<int>(validViews);
        report.rmsOk = report.rmsErrorPx < 0.5;
        report.rmsGrade = gradeLessIsBetter(report.rmsErrorPx, 0.25, 0.35, 0.50);
        report.meanViewGrade = gradeLessIsBetter(report.meanViewErrorPx, 0.25, 0.35, 0.50);
        report.maxViewGrade = gradeLessIsBetter(report.maxViewErrorPx, 0.45, 0.65, 0.90);
        report.maxCornerGrade = gradeLessIsBetter(report.maxCornerErrorPx, 1.0, 1.5, 2.5);
    }

    updateVerdict(report);
}

void CalibrationMetrics::evaluateCoverage(
    int sampleCount,
    int gridCoverageCells,
    CalibrationQualityReport &report) {
    report.sampleCount = sampleCount;
    report.gridCoverage = std::clamp(gridCoverageCells, 0, 9);
    if (sampleCount >= 25 && report.gridCoverage == 9) {
        report.coverageGrade = "EXCELLENT";
    } else if (sampleCount >= 20 && report.gridCoverage == 9) {
        report.coverageGrade = "GOOD";
    } else if (sampleCount >= 15 && report.gridCoverage >= 7) {
        report.coverageGrade = "ACCEPTABLE";
    } else {
        report.coverageGrade = "POOR";
    }
    updateVerdict(report);
}

EulerAngles CalibrationMetrics::rotationMatrixToEulerZYX(const cv::Mat &R) {
    EulerAngles out;
    if (R.empty() || R.rows != 3 || R.cols != 3) {
        return out;
    }

    cv::Mat R64;
    R.convertTo(R64, CV_64F);
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            if (!std::isfinite(R64.at<double>(r, c))) {
                return out;
            }
        }
    }

    // R = Rz(yaw) * Ry(pitch) * Rx(roll)
    const double sinPitch = std::clamp(-R64.at<double>(2, 0), -1.0, 1.0);
    const double pitch = std::asin(sinPitch);
    double roll = 0.0;
    double yaw = 0.0;

    if (std::fabs(std::cos(pitch)) > 1e-6) {
        roll = std::atan2(R64.at<double>(2, 1), R64.at<double>(2, 2));
        yaw  = std::atan2(R64.at<double>(1, 0), R64.at<double>(0, 0));
    } else {
        // Trường hợp gimbal lock (|pitch| ≈ 90 deg)
        roll = 0.0;
        yaw  = std::atan2(-R64.at<double>(0, 1), R64.at<double>(1, 1));
    }

    if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
        return out;
    }

    out.valid = true;
    out.rollRad = roll;
    out.pitchRad = pitch;
    out.yawRad = yaw;
    out.rollDeg = roll * kRadToDeg;
    out.pitchDeg = pitch * kRadToDeg;
    out.yawDeg = yaw * kRadToDeg;
    return out;
}

EulerAngles CalibrationMetrics::markerRvecToBodyFRDEuler(const cv::Vec3d &rvec) {
    EulerAngles out;
    if (!std::isfinite(rvec[0]) || !std::isfinite(rvec[1]) || !std::isfinite(rvec[2])) {
        return out;
    }

    cv::Mat R_c_t;
    cv::Rodrigues(rvec, R_c_t);

    // Camera Optical {C} -> BODY_FRD {B}: X_B = -Y_C, Y_B = +X_C, Z_B = +Z_C
    static const cv::Mat R_b_c = (cv::Mat_<double>(3, 3) <<
        0.0, -1.0, 0.0,
        1.0,  0.0, 0.0,
        0.0,  0.0, 1.0);

    // Tag frame (IPPE_SQUARE TL..BL) -> Tag FRD frame tại tư thế phẳng hướng thẳng vào camera
    static const cv::Mat R_tfrd_t = (cv::Mat_<double>(3, 3) <<
        0.0, 1.0,  0.0,
        1.0, 0.0,  0.0,
        0.0, 0.0, -1.0);

    const cv::Mat R_b_tfrd = R_b_c * R_c_t * R_tfrd_t.t();
    return rotationMatrixToEulerZYX(R_b_tfrd);
}

EulerAngles CalibrationMetrics::chessboardRvecToBodyFRDEuler(const cv::Vec3d &rvec) {
    EulerAngles out;
    if (!std::isfinite(rvec[0]) || !std::isfinite(rvec[1]) || !std::isfinite(rvec[2])) {
        return out;
    }

    cv::Mat R_c_cb;
    cv::Rodrigues(rvec, R_c_cb);

    static const cv::Mat R_b_c = (cv::Mat_<double>(3, 3) <<
        0.0, -1.0, 0.0,
        1.0,  0.0, 0.0,
        0.0,  0.0, 1.0);

    // Bàn cờ phẳng đối diện camera có R_c_cb = I_3 => R_b_cbfrd = R_b_c * R_c_cb * R_b_c^T
    const cv::Mat R_b_cbfrd = R_b_c * R_c_cb * R_b_c.t();
    return rotationMatrixToEulerZYX(R_b_cbfrd);
}

} // namespace precland
