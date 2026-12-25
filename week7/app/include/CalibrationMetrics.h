#pragma once

#include "YamlCalibrationLoader.h"

#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace precland {

struct EulerAngles {
    bool valid = false;
    double rollRad = 0.0;
    double pitchRad = 0.0;
    double yawRad = 0.0;
    double rollDeg = 0.0;
    double pitchDeg = 0.0;
    double yawDeg = 0.0;
};

struct CalibrationQualityReport {
    double rmsErrorPx = -1.0;        // Sai số tái chiếu RMS tổng (px)
    double meanViewErrorPx = -1.0;   // Trung bình RMSE theo từng mẫu (px)
    double maxViewErrorPx = -1.0;    // Mẫu có RMSE lớn nhất (px)
    double maxCornerErrorPx = -1.0;  // Sai số góc đơn lớn nhất (px)
    int worstViewIndex = -1;         // Chỉ số (0-based) của mẫu tệ nhất
    std::vector<double> perViewRmsPx;

    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double aspectDiffPct = 0.0;      // 100 * |fx - fy| / max(fx, fy)
    double cxOffsetPx = 0.0;         // cx - W/2
    double cyOffsetPx = 0.0;         // cy - H/2
    double cxOffsetPct = 0.0;        // 100 * |cx - W/2| / W
    double cyOffsetPct = 0.0;        // 100 * |cy - H/2| / H
    double maxCenterOffsetPct = 0.0; // max(cxOffsetPct, cyOffsetPct)
    double hfovDeg = 0.0;            // 2 * atan(W / (2*fx))
    double vfovDeg = 0.0;            // 2 * atan(H / (2*fy))
    double k1 = 0.0;
    double k2 = 0.0;
    double p1 = 0.0;
    double p2 = 0.0;
    double k3 = 0.0;
    double maxTangential = 0.0;      // max(|p1|, |p2|)

    int sampleCount = 0;
    int gridCoverage = 0;            // 0..9

    // Xếp hạng từng chỉ số: "EXCELLENT" | "GOOD" | "ACCEPTABLE" | "POOR" | "N/A"
    std::string rmsGrade = "N/A";
    std::string meanViewGrade = "N/A";
    std::string maxViewGrade = "N/A";
    std::string maxCornerGrade = "N/A";
    std::string aspectGrade = "N/A";
    std::string centerGrade = "N/A";
    std::string distortionGrade = "N/A";
    std::string coverageGrade = "N/A";

    bool rmsOk = false;              // rmsErrorPx >= 0 && rmsErrorPx < 0.5
    bool aspectOk = false;           // aspectDiffPct < 2.0
    bool principalPointOk = false;   // maxCenterOffsetPct <= 12.0
    bool distortionOk = false;       // maxTangential < 0.05 && |k3| < 1.0
    bool k3HighWarning = false;      // |k3| >= 0.5
    std::string verdict = "UNKNOWN"; // "EXCELLENT" | "GOOD" | "ACCEPTABLE" | "POOR"
};

class CalibrationMetrics {
public:
    // Tính sai số tái chiếu RMSE (px) cho 1 frame bằng cv::projectPoints
    static double computeFrameReprojError(
        const std::vector<cv::Point3f> &objPts,
        const std::vector<cv::Point2f> &imgPts,
        cv::InputArray rvec,
        cv::InputArray tvec,
        const cv::Mat &cameraMatrix,
        const cv::Mat &distCoeffs,
        double *outMaxCornerErrPx = nullptr,
        std::vector<cv::Point2f> *outProjectedPts = nullptr);

    // Đánh giá tính hợp lý của nội tại K, D, HFOV, tỉ lệ fx/fy, tâm (cx,cy), cảnh báo k3
    static CalibrationQualityReport evaluateIntrinsics(const CameraCalibration &calib);

    // Tính sai số tái chiếu theo từng mẫu (Mean / Max / Worst sample #) và cập nhật verdict
    static void evaluateReprojection(
        const std::vector<std::vector<cv::Point3f>> &objectPoints,
        const std::vector<std::vector<cv::Point2f>> &imagePoints,
        const std::vector<cv::Mat> &rvecs,
        const std::vector<cv::Mat> &tvecs,
        const cv::Mat &cameraMatrix,
        const cv::Mat &distCoeffs,
        CalibrationQualityReport &report);

    // Đánh giá độ phủ 3x3 & số lượng mẫu
    static void evaluateCoverage(
        int sampleCount,
        int gridCoverageCells,
        CalibrationQualityReport &report);

    // Xếp hạng 4 bậc cho chỉ số "càng nhỏ càng tốt"
    static std::string gradeLessIsBetter(
        double val,
        double excMax,
        double goodMax,
        double accMax);

    // Chuyển ma trận xoay 3x3 sang góc Euler ZYX chuẩn hàng không (R = Rz(yaw) * Ry(pitch) * Rx(roll))
    static EulerAngles rotationMatrixToEulerZYX(const cv::Mat &R);

    // Quy đổi rvec từ solvePnP (SOLVEPNP_IPPE_SQUARE, TL..BL) sang Roll/Pitch/Yaw trong hệ BODY_FRD
    // Khi marker phẳng hướng thẳng vào camera: (0, 0, 0) deg; xoay CW trên ảnh: Yaw > 0
    static EulerAngles markerRvecToBodyFRDEuler(const cv::Vec3d &rvec);

    // Quy đổi rvec bàn cờ hiệu chuẩn sang Roll/Pitch/Yaw trong hệ BODY_FRD
    // Khi bàn cờ phẳng hướng thẳng vào camera: (0, 0, 0) deg; xoay CW trên ảnh: Yaw > 0
    static EulerAngles chessboardRvecToBodyFRDEuler(const cv::Vec3d &rvec);
};

} // namespace precland
