#include "CalibrationMetrics.h"
#include "CameraInMarkerEstimator.h"
#include "FrameTransformer.h"
#include "TagPoseEstimator.h"
#include "V4l2CameraFix.h"
#include "WebcamMirrorController.h"
#include "YamlCalibrationLoader.h"
#include "YawAlignHelper.h"

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

bool approx(float a, float b, float eps = 0.03f) {
    return std::fabs(a - b) <= eps;
}

bool approxD(double a, double b, double eps = 1e-6) {
    return std::fabs(a - b) <= eps;
}

void require(bool cond, const char *msg) {
    if (!cond) {
        std::cerr << "[VISION UNIT TEST FAILED] " << msg << std::endl;
        std::exit(1);
    }
}

void drawSyntheticTag(
    cv::Mat &canvas,
    const cv::Ptr<cv::aruco::Dictionary> &dict,
    int id,
    const cv::Mat &K,
    float xCamM,
    float yCamM,
    float zCamM,
    float tagSizeM) {
    cv::Mat markerGray, markerBgr;
    // API OpenCV 4.5.4 (KHÔNG dùng generateImageMarker của 4.7+)
    cv::aruco::drawMarker(dict, id, 320, markerGray, 1);
    cv::cvtColor(markerGray, markerBgr, cv::COLOR_GRAY2BGR);

    const float h = tagSizeM * 0.5f;
    const double fx = K.at<double>(0, 0);
    const double fy = K.at<double>(1, 1);
    const double cx = K.at<double>(0, 2);
    const double cy = K.at<double>(1, 2);

    const std::vector<cv::Point3f> c3d = {
        {xCamM - h, yCamM - h, zCamM},
        {xCamM + h, yCamM - h, zCamM},
        {xCamM + h, yCamM + h, zCamM},
        {xCamM - h, yCamM + h, zCamM}
    };
    std::vector<cv::Point2f> dst;
    for (const auto &p : c3d) {
        dst.emplace_back(static_cast<float>(fx * p.x / p.z + cx),
                         static_cast<float>(fy * p.y / p.z + cy));
    }
    const float s = static_cast<float>(markerBgr.cols);
    const std::vector<cv::Point2f> src = {{0, 0}, {s, 0}, {s, s}, {0, s}};
    cv::Mat H = cv::getPerspectiveTransform(src, dst);
    cv::warpPerspective(markerBgr, canvas, H, canvas.size(), cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);
}

void writeTextFile(const std::filesystem::path &path, const std::string &content) {
    std::ofstream ofs(path);
    require(ofs.is_open(), "Failed to create temp YAML file");
    ofs << content;
    ofs.close();
}

void testYamlCalibrationLoader() {
    using precland::CameraCalibration;
    using precland::YamlCalibrationLoader;

    const auto tmpDir = std::filesystem::temp_directory_path() / "wing_delivery_calib_test";
    std::filesystem::create_directories(tmpDir);

    std::string err;

    // 1. Round-trip save() + load()
    {
        CameraCalibration out;
        out.imageWidth = 640;
        out.imageHeight = 480;
        out.cameraMatrix = (cv::Mat_<double>(3, 3) <<
            612.5, 0.0, 318.2,
            0.0, 610.8, 241.7,
            0.0, 0.0, 1.0);
        out.distCoeffs = (cv::Mat_<double>(1, 5) << -0.12, 0.04, 0.001, -0.002, 0.005);
        out.reprojectionError = 0.312;

        const auto yamlPath = tmpDir / "roundtrip.yaml";
        require(YamlCalibrationLoader::save(yamlPath.string(), out, &err),
                "YamlCalibrationLoader::save failed");

        CameraCalibration loaded;
        require(YamlCalibrationLoader::load(yamlPath.string(), loaded, &err),
                "YamlCalibrationLoader::load round-trip failed");
        require(loaded.imageWidth == 640 && loaded.imageHeight == 480,
                "Loaded image dimensions mismatch");
        require(loaded.cameraMatrix.rows == 3 && loaded.cameraMatrix.cols == 3 &&
                    loaded.cameraMatrix.type() == CV_64F,
                "Loaded camera_matrix must be 3x3 CV_64F");
        require(approxD(loaded.cameraMatrix.at<double>(0, 0), 612.5) &&
                    approxD(loaded.cameraMatrix.at<double>(1, 1), 610.8) &&
                    approxD(loaded.cameraMatrix.at<double>(0, 2), 318.2) &&
                    approxD(loaded.cameraMatrix.at<double>(1, 2), 241.7),
                "Loaded camera_matrix values mismatch");
        require(loaded.distCoeffs.rows == 1 && loaded.distCoeffs.cols == 5 &&
                    loaded.distCoeffs.type() == CV_64F,
                "Loaded dist_coeffs must be 1x5 CV_64F");
        require(approxD(loaded.distCoeffs.at<double>(0, 0), -0.12) &&
                    approxD(loaded.distCoeffs.at<double>(0, 4), 0.005),
                "Loaded dist_coeffs values mismatch");
        require(approxD(loaded.reprojectionError, 0.312),
                "Loaded reprojection_error mismatch");
    }

    // 2. Load config/camera_and_tag.yaml (no reprojection_error field)
    {
        CameraCalibration loaded;
        const std::string cfgPath = "/home/nxd/INTERN_TERM/week7/config/camera_and_tag.yaml";
        require(YamlCalibrationLoader::load(cfgPath, loaded, &err),
                "Loading config/camera_and_tag.yaml failed");
        require(loaded.imageWidth == 800 && loaded.imageHeight == 600 &&
                    approxD(loaded.cameraMatrix.at<double>(0, 0), 400.0) &&
                    loaded.reprojectionError < 0.0,
                "config/camera_and_tag.yaml values mismatch");
    }

    // 3. Load 5x1 column dist_coeffs -> normalized to 1x5
    {
        const auto colPath = tmpDir / "dist_5x1.yaml";
        writeTextFile(colPath,
                      "%YAML:1.0\n---\n"
                      "image_width: 640\n"
                      "image_height: 480\n"
                      "camera_matrix: !!opencv-matrix\n"
                      "  rows: 3\n  cols: 3\n  dt: d\n"
                      "  data: [ 600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0 ]\n"
                      "dist_coeffs: !!opencv-matrix\n"
                      "  rows: 5\n  cols: 1\n  dt: d\n"
                      "  data: [ 0.1, -0.2, 0.0, 0.0, 0.03 ]\n");
        CameraCalibration loaded;
        require(YamlCalibrationLoader::load(colPath.string(), loaded, &err),
                "5x1 dist_coeffs YAML load failed");
        require(loaded.distCoeffs.rows == 1 && loaded.distCoeffs.cols == 5 &&
                    approxD(loaded.distCoeffs.at<double>(0, 1), -0.2),
                "5x1 dist_coeffs normalization to 1x5 failed");
    }

    // 4. Error cases
    {
        CameraCalibration loaded;
        err.clear();
        require(!YamlCalibrationLoader::load((tmpDir / "does_not_exist.yaml").string(), loaded, &err) && !err.empty(),
                "Nonexistent file must fail");

        const auto badKShape = tmpDir / "bad_k_shape.yaml";
        writeTextFile(badKShape,
                      "%YAML:1.0\n---\n"
                      "image_width: 640\nimage_height: 480\n"
                      "camera_matrix: !!opencv-matrix\n"
                      "  rows: 2\n  cols: 2\n  dt: d\n"
                      "  data: [ 600.0, 0.0, 0.0, 600.0 ]\n"
                      "dist_coeffs: !!opencv-matrix\n"
                      "  rows: 1\n  cols: 5\n  dt: d\n"
                      "  data: [ 0, 0, 0, 0, 0 ]\n");
        err.clear();
        require(!YamlCalibrationLoader::load(badKShape.string(), loaded, &err) && !err.empty(),
                "2x2 camera_matrix must fail");

        const auto badFx = tmpDir / "bad_fx.yaml";
        writeTextFile(badFx,
                      "%YAML:1.0\n---\n"
                      "image_width: 640\nimage_height: 480\n"
                      "camera_matrix: !!opencv-matrix\n"
                      "  rows: 3\n  cols: 3\n  dt: d\n"
                      "  data: [ 0.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0 ]\n"
                      "dist_coeffs: !!opencv-matrix\n"
                      "  rows: 1\n  cols: 5\n  dt: d\n"
                      "  data: [ 0, 0, 0, 0, 0 ]\n");
        err.clear();
        require(!YamlCalibrationLoader::load(badFx.string(), loaded, &err) && !err.empty(),
                "Non-positive fx must fail");

        const auto badNan = tmpDir / "bad_nan.yaml";
        writeTextFile(badNan,
                      "%YAML:1.0\n---\n"
                      "image_width: 640\nimage_height: 480\n"
                      "camera_matrix: !!opencv-matrix\n"
                      "  rows: 3\n  cols: 3\n  dt: d\n"
                      "  data: [ .NaN, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0 ]\n"
                      "dist_coeffs: !!opencv-matrix\n"
                      "  rows: 1\n  cols: 5\n  dt: d\n"
                      "  data: [ 0, 0, 0, 0, 0 ]\n");
        err.clear();
        require(!YamlCalibrationLoader::load(badNan.string(), loaded, &err) && !err.empty(),
                "NaN in camera_matrix must fail");

        const auto badW = tmpDir / "bad_w.yaml";
        writeTextFile(badW,
                      "%YAML:1.0\n---\n"
                      "image_width: 0\nimage_height: 480\n"
                      "camera_matrix: !!opencv-matrix\n"
                      "  rows: 3\n  cols: 3\n  dt: d\n"
                      "  data: [ 600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0 ]\n"
                      "dist_coeffs: !!opencv-matrix\n"
                      "  rows: 1\n  cols: 5\n  dt: d\n"
                      "  data: [ 0, 0, 0, 0, 0 ]\n");
        err.clear();
        require(!YamlCalibrationLoader::load(badW.string(), loaded, &err) && !err.empty(),
                "Non-positive image_width must fail");
    }

    std::filesystem::remove_all(tmpDir);
}

void testWebcamFrameTransformAndGuards() {
    using precland::CameraMount;
    using precland::FrameTransformer;

    // 4 hướng của front_webcam (không cộng downward Z offset)
    auto tfUp    = FrameTransformer::cameraToBodyFRD({true,  0.00f, -0.40f, 1.20f, 100}, 0.0f, 0.0f, 0.05f, CameraMount::FrontWebcam);
    auto tfDown  = FrameTransformer::cameraToBodyFRD({true,  0.00f, +0.40f, 1.20f, 100}, 0.0f, 0.0f, 0.05f, CameraMount::FrontWebcam);
    auto tfRight = FrameTransformer::cameraToBodyFRD({true, +0.30f,  0.00f, 1.20f, 100}, 0.0f, 0.0f, 0.05f, CameraMount::FrontWebcam);
    auto tfLeft  = FrameTransformer::cameraToBodyFRD({true, -0.30f,  0.00f, 1.20f, 100}, 0.0f, 0.0f, 0.05f, CameraMount::FrontWebcam);

    require(tfUp.valid && approx(tfUp.xFwdM, +0.40f, 1e-4f) && approx(tfUp.yRightM, 0.0f, 1e-4f) &&
                approx(tfUp.zDownM, 1.20f, 1e-4f) && approx(tfUp.distanceM, std::hypot(0.40f, 1.20f), 1e-4f),
            "front_webcam UP sign/dist mismatch");
    require(tfDown.valid && approx(tfDown.xFwdM, -0.40f, 1e-4f), "front_webcam DOWN sign mismatch");
    require(tfRight.valid && approx(tfRight.yRightM, +0.30f, 1e-4f), "front_webcam RIGHT sign mismatch");
    require(tfLeft.valid && approx(tfLeft.yRightM, -0.30f, 1e-4f), "front_webcam LEFT sign mismatch");

    // Vector 3D Pytago chuẩn (0.3, -0.4, 1.2) -> norm = 1.3
    auto tf3d = FrameTransformer::cameraToBodyFRD({true, +0.30f, -0.40f, 1.20f, 200}, 0.0f, 0.0f, 0.05f, CameraMount::FrontWebcam);
    require(tf3d.valid && approx(tf3d.xFwdM, +0.40f, 1e-4f) &&
                approx(tf3d.yRightM, +0.30f, 1e-4f) &&
                approx(tf3d.zDownM, +1.20f, 1e-4f) &&
                approx(tf3d.distanceM, 1.30f, 1e-4f),
            "front_webcam 3D vector / norm(tvec) mismatch");

    // Phòng thủ: z <= 0, NaN, Inf, invalid cho cả Downward và FrontWebcam
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    const float inf  = std::numeric_limits<float>::infinity();
    const CameraMount mounts[] = {CameraMount::Downward, CameraMount::FrontWebcam};
    for (auto m : mounts) {
        require(!FrameTransformer::cameraToBodyFRD({true, 0.0f, 0.0f,  0.0f, 0}, 0, 0, 0.05f, m).valid, "z=0 must be invalid");
        require(!FrameTransformer::cameraToBodyFRD({true, 0.0f, 0.0f, -1.0f, 0}, 0, 0, 0.05f, m).valid, "z<0 must be invalid");
        require(!FrameTransformer::cameraToBodyFRD({true, qnan, 0.0f,  1.0f, 0}, 0, 0, 0.05f, m).valid, "NaN x must be invalid");
        require(!FrameTransformer::cameraToBodyFRD({true, 0.0f,  inf,  1.0f, 0}, 0, 0, 0.05f, m).valid, "+Inf y must be invalid");
        require(!FrameTransformer::cameraToBodyFRD({true, 0.0f, 0.0f, -inf,  0}, 0, 0, 0.05f, m).valid, "-Inf z must be invalid");
        require(!FrameTransformer::cameraToBodyFRD({false, 0.1f, 0.2f, 1.0f, 0}, 0, 0, 0.05f, m).valid, "invalid flag must be invalid");
    }
}

void testWebcamMultiDictionaryAndMirrorInvariance() {
    using precland::CameraMount;
    using precland::TagPoseEstimator;
    using precland::VisionConfig;

    const cv::Mat K = (cv::Mat_<double>(3, 3) <<
        600.0,   0.0, 320.0,
          0.0, 600.0, 240.0,
          0.0,   0.0,   1.0);
    const cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);

    struct DictCase {
        const char *dictCli;
        cv::aruco::PREDEFINED_DICTIONARY_NAME dictEnum;
        const char *refineCli;
    };
    const std::vector<DictCase> cases = {
        {"aruco_6x6_50", cv::aruco::DICT_6X6_50, "subpix"},
        {"aruco_6x6_50", cv::aruco::DICT_6X6_50, "contour"},
        {"aruco_4x4_50", cv::aruco::DICT_4X4_50, "subpix"},
    };

    for (const auto &tc : cases) {
        VisionConfig cfg;
        cfg.imageWidth = 640;
        cfg.imageHeight = 480;
        cfg.cameraMatrix = K;
        cfg.distCoeffs = D;
        cfg.dictionaryName = tc.dictCli;
        cfg.cornerRefinement = tc.refineCli;
        cfg.mount = CameraMount::FrontWebcam;
        cfg.validTagId = 0;
        cfg.tagSizeM = 0.15f;
        cfg.camOffsetXFrdM = 0.0f;
        cfg.camOffsetYFrdM = 0.0f;
        cfg.camOffsetZFrdM = 0.0f;

        TagPoseEstimator est;
        std::string err;
        require(est.configure(cfg, &err), "Webcam multi-dict TagPoseEstimator configure failed");

        auto dict = cv::aruco::getPredefinedDictionary(tc.dictEnum);
        cv::Mat img(480, 640, CV_8UC3, cv::Scalar(220, 220, 220));
        // ID=0 hợp lệ ở (+0.18, -0.12, 1.00) m + ID=7 nhiễu bên trái dưới
        drawSyntheticTag(img, dict, 0, K, +0.18f, -0.12f, 1.00f, 0.15f);
        drawSyntheticTag(img, dict, 7, K, -0.22f, +0.14f, 1.00f, 0.15f);

        auto rRaw = est.estimate(img, 1234, true, false);
        require(rRaw.detected && rRaw.validTagId == 0 && rRaw.rejectedWrongIdCount == 1,
                "Webcam multi-dict detection/filtering failed");
        require(rRaw.reprojErrorPx >= 0.0 && rRaw.reprojErrorPx < 1.0 &&
                    rRaw.maxCornerErrorPx >= rRaw.reprojErrorPx,
                "PnP reprojection error out of expected bounds");
        require(approx(rRaw.targetFrd.xFwdM, +0.12f, 0.03f), "front_webcam X_FRD mismatch");
        require(approx(rRaw.targetFrd.yRightM, +0.18f, 0.03f), "front_webcam Y_FRD mismatch");
        require(approx(rRaw.targetFrd.zDownM, +1.00f, 0.03f), "front_webcam Z_FRD mismatch");
        const float expectedDist = static_cast<float>(cv::norm(rRaw.tvec));
        require(approx(rRaw.targetFrd.distanceM, expectedDist, 1e-3f),
                "front_webcam distance must equal norm(tvec)");

        // Xác minh --mirror-preview KHÔNG làm thay đổi tvec / BODY_FRD
        auto rMirror = est.estimate(img, 1234, true, true);
        require(rMirror.detected && rMirror.validTagId == 0 && rMirror.rejectedWrongIdCount == 1,
                "Mirror preview broke detection");
        require(approx(rMirror.targetFrd.xFwdM, rRaw.targetFrd.xFwdM, 1e-5f) &&
                    approx(rMirror.targetFrd.yRightM, rRaw.targetFrd.yRightM, 1e-5f) &&
                    approx(rMirror.targetFrd.zDownM, rRaw.targetFrd.zDownM, 1e-5f) &&
                    approx(rMirror.targetFrd.distanceM, rRaw.targetFrd.distanceM, 1e-5f),
                "mirrorPreview MUST NOT alter pose/BODY_FRD!");
        require(!rMirror.debugImage.empty() && rMirror.debugImage.size() == img.size(),
                "mirrorPreview debugImage must match input size");
    }
}

void testCalibrationMetricsAndReproj() {
    using precland::CalibrationMetrics;
    using precland::CameraCalibration;

    // 1. Calib xuất sắc -> verdict == EXCELLENT
    {
        CameraCalibration exc;
        exc.imageWidth = 640;
        exc.imageHeight = 480;
        exc.cameraMatrix = (cv::Mat_<double>(3, 3) <<
            600.0, 0.0, 322.0,
            0.0, 601.0, 238.0,
            0.0, 0.0, 1.0);
        exc.distCoeffs = (cv::Mat_<double>(1, 5) << -0.10, 0.05, 0.001, -0.001, 0.05);
        exc.reprojectionError = 0.20;

        auto r = CalibrationMetrics::evaluateIntrinsics(exc);
        require(r.rmsOk && r.aspectOk && r.principalPointOk && r.distortionOk && !r.k3HighWarning,
                "Excellent calibration flags failed");
        require(r.rmsGrade == "EXCELLENT" && r.aspectGrade == "EXCELLENT" &&
                    r.centerGrade == "EXCELLENT" && r.distortionGrade == "EXCELLENT" &&
                    r.verdict == "EXCELLENT",
                "Excellent calibration verdict must be EXCELLENT");
        require(r.hfovDeg > 45.0 && r.hfovDeg < 75.0, "HFOV out of expected range");
    }

    // 2. Calib tốt -> verdict == GOOD
    {
        CameraCalibration good;
        good.imageWidth = 640;
        good.imageHeight = 480;
        good.cameraMatrix = (cv::Mat_<double>(3, 3) <<
            600.0, 0.0, 322.0,
            0.0, 603.0, 238.0,
            0.0, 0.0, 1.0);
        good.distCoeffs = (cv::Mat_<double>(1, 5) << -0.10, 0.05, 0.002, -0.002, 0.30);
        good.reprojectionError = 0.30;

        auto r = CalibrationMetrics::evaluateIntrinsics(good);
        require(r.rmsGrade == "GOOD" && r.distortionGrade == "GOOD" && r.verdict == "GOOD",
                "Good calibration verdict must be GOOD");
    }

    // 3. Calib chấp nhận (mô phỏng webcam_calib.yaml thực tế 0.463 px, k3=-0.762)
    {
        CameraCalibration acc;
        acc.imageWidth = 640;
        acc.imageHeight = 480;
        acc.cameraMatrix = (cv::Mat_<double>(3, 3) <<
            584.8, 0.0, 327.6,
            0.0, 583.1, 230.8,
            0.0, 0.0, 1.0);
        acc.distCoeffs = (cv::Mat_<double>(1, 5) << -0.186, 0.452, -0.0024, 0.0055, -0.762);
        acc.reprojectionError = 0.463;

        auto r = CalibrationMetrics::evaluateIntrinsics(acc);
        require(r.rmsOk && r.k3HighWarning && r.aspectGrade == "EXCELLENT" &&
                    r.centerGrade == "EXCELLENT" && r.verdict == "ACCEPTABLE",
                "Acceptable calibration scorecard mismatch");
    }

    // 4. Calib kém (fx/fy lệch lớn & RMS >= 0.5) -> verdict == POOR
    {
        CameraCalibration bad;
        bad.imageWidth = 640;
        bad.imageHeight = 480;
        bad.cameraMatrix = (cv::Mat_<double>(3, 3) <<
            600.0, 0.0, 320.0,
            0.0, 500.0, 240.0,
            0.0, 0.0, 1.0);
        bad.distCoeffs = (cv::Mat_<double>(1, 5) << 0.0, 0.0, 0.0, 0.0, 0.8);
        bad.reprojectionError = 0.85;

        auto r = CalibrationMetrics::evaluateIntrinsics(bad);
        require(!r.rmsOk && !r.aspectOk && r.k3HighWarning &&
                    r.rmsGrade == "POOR" && r.aspectGrade == "POOR" && r.verdict == "POOR",
                "Bad calibration must trigger POOR");
    }

    // 5. Coverage grading
    {
        precland::CalibrationQualityReport r;
        r.rmsOk = true;
        r.aspectOk = true;
        r.principalPointOk = true;
        r.distortionOk = true;
        r.rmsGrade = "EXCELLENT";
        CalibrationMetrics::evaluateCoverage(26, 9, r);
        require(r.coverageGrade == "EXCELLENT", "26 samples 9/9 cells must be EXCELLENT");
        CalibrationMetrics::evaluateCoverage(16, 8, r);
        require(r.coverageGrade == "ACCEPTABLE", "16 samples 8/9 cells must be ACCEPTABLE");
        CalibrationMetrics::evaluateCoverage(12, 5, r);
        require(r.coverageGrade == "POOR", "12 samples 5/9 cells must be POOR");
    }

    // 3. computeFrameReprojError trên chiếu chuẩn (~0 px) và nhiễu +1.0 px chính xác
    {
        const cv::Mat K = (cv::Mat_<double>(3, 3) <<
            585.0, 0.0, 320.0,
            0.0, 583.0, 240.0,
            0.0, 0.0, 1.0);
        const cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);
        const std::vector<cv::Point3f> obj = {
            {-0.05f,  0.05f, 0.0f},
            { 0.05f,  0.05f, 0.0f},
            { 0.05f, -0.05f, 0.0f},
            {-0.05f, -0.05f, 0.0f}
        };
        const cv::Vec3d rvec(0.05, -0.03, 0.10);
        const cv::Vec3d tvec(0.02, -0.01, 0.80);

        std::vector<cv::Point2f> proj;
        cv::projectPoints(obj, rvec, tvec, K, D, proj);

        double maxErr = -1.0;
        const double exactErr = CalibrationMetrics::computeFrameReprojError(
            obj, proj, rvec, tvec, K, D, &maxErr);
        require(exactErr >= 0.0 && exactErr < 1e-4 && maxErr < 1e-4,
                "Exact projection must have ~0 px reprojection error");

        std::vector<cv::Point2f> shifted = proj;
        for (auto &pt : shifted) {
            pt.x += 1.0f;
        }
        const double shiftedErr = CalibrationMetrics::computeFrameReprojError(
            obj, shifted, rvec, tvec, K, D, &maxErr);
        require(approxD(shiftedErr, 1.0, 1e-4) && approxD(maxErr, 1.0, 1e-4),
                "Shifted +1px projection must report 1.0 px reprojection error");
    }
}

cv::Mat makeRzyx(double rollDeg, double pitchDeg, double yawDeg) {
    constexpr double kD2R = M_PI / 180.0;
    const double r = rollDeg * kD2R;
    const double p = pitchDeg * kD2R;
    const double y = yawDeg * kD2R;
    const cv::Mat Rx = (cv::Mat_<double>(3, 3) <<
        1.0, 0.0, 0.0,
        0.0, std::cos(r), -std::sin(r),
        0.0, std::sin(r),  std::cos(r));
    const cv::Mat Ry = (cv::Mat_<double>(3, 3) <<
         std::cos(p), 0.0, std::sin(p),
         0.0,         1.0, 0.0,
        -std::sin(p), 0.0, std::cos(p));
    const cv::Mat Rz = (cv::Mat_<double>(3, 3) <<
        std::cos(y), -std::sin(y), 0.0,
        std::sin(y),  std::cos(y), 0.0,
        0.0,          0.0,         1.0);
    return Rz * Ry * Rx;
}

void testRotationAnglesCalculation() {
    using precland::CalibrationMetrics;
    using precland::CameraMount;
    using precland::TagPoseEstimator;
    using precland::VisionConfig;

    static const cv::Mat R_b_c = (cv::Mat_<double>(3, 3) <<
        0.0, -1.0, 0.0,
        1.0,  0.0, 0.0,
        0.0,  0.0, 1.0);
    static const cv::Mat R_tfrd_t = (cv::Mat_<double>(3, 3) <<
        0.0, 1.0,  0.0,
        1.0, 0.0,  0.0,
        0.0, 0.0, -1.0);

    // 1. Marker analytical recovery (neutral, pure axes, combined)
    struct RpyCase { double r, p, y; };
    const std::vector<RpyCase> markerCases = {
        {  0.0,   0.0,   0.0},
        {  0.0,   0.0,  30.0},
        {  0.0,   0.0, -45.0},
        {  0.0,  20.0,   0.0},
        { 15.0,   0.0,   0.0},
        {-12.0,  18.0,  35.0}
    };
    for (const auto &c : markerCases) {
        const cv::Mat R_b_tfrd = makeRzyx(c.r, c.p, c.y);
        const cv::Mat R_c_t = R_b_c.t() * R_b_tfrd * R_tfrd_t;
        cv::Vec3d rvec{};
        cv::Rodrigues(R_c_t, rvec);
        const auto e = CalibrationMetrics::markerRvecToBodyFRDEuler(rvec);
        require(e.valid &&
                    approxD(e.rollDeg, c.r, 1e-3) &&
                    approxD(e.pitchDeg, c.p, 1e-3) &&
                    approxD(e.yawDeg, c.y, 1e-3),
                "markerRvecToBodyFRDEuler analytical recovery failed");
    }

    // 2. Chessboard analytical recovery
    const std::vector<RpyCase> cbCases = {
        {  0.0,   0.0,   0.0},
        {-10.0,  15.0,  30.0}
    };
    for (const auto &c : cbCases) {
        const cv::Mat R_b_cbfrd = makeRzyx(c.r, c.p, c.y);
        const cv::Mat R_c_cb = R_b_c.t() * R_b_cbfrd * R_b_c;
        cv::Vec3d rvec{};
        cv::Rodrigues(R_c_cb, rvec);
        const auto e = CalibrationMetrics::chessboardRvecToBodyFRDEuler(rvec);
        require(e.valid &&
                    approxD(e.rollDeg, c.r, 1e-3) &&
                    approxD(e.pitchDeg, c.p, 1e-3) &&
                    approxD(e.yawDeg, c.y, 1e-3),
                "chessboardRvecToBodyFRDEuler analytical recovery failed");
    }

    // 3. End-to-end synthetic rotated DICT_6X6_50 marker (+25 deg CW around optical axis -> Yaw = +25 deg)
    {
        const cv::Mat K = (cv::Mat_<double>(3, 3) <<
            600.0,   0.0, 320.0,
              0.0, 600.0, 240.0,
              0.0,   0.0,   1.0);
        const cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);
        auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_50);
        cv::Mat markerGray, markerBgr;
        cv::aruco::drawMarker(dict, 0, 320, markerGray, 1);
        cv::cvtColor(markerGray, markerBgr, cv::COLOR_GRAY2BGR);

        const double h = 0.075; // 0.15 m marker
        const double z = 1.00;
        const double theta = 25.0 * M_PI / 180.0; // CW in image (+X right, +Y down)
        const double ct = std::cos(theta);
        const double st = std::sin(theta);

        const std::vector<cv::Point2f> local = {{-h, -h}, {h, -h}, {h, h}, {-h, h}};
        std::vector<cv::Point2f> dst;
        for (const auto &p : local) {
            const double xc = ct * p.x - st * p.y;
            const double yc = st * p.x + ct * p.y;
            dst.emplace_back(static_cast<float>(600.0 * xc / z + 320.0),
                             static_cast<float>(600.0 * yc / z + 240.0));
        }

        cv::Mat canvas(480, 640, CV_8UC3, cv::Scalar(220, 220, 220));
        const float s = static_cast<float>(markerBgr.cols);
        const std::vector<cv::Point2f> src = {{0, 0}, {s, 0}, {s, s}, {0, s}};
        cv::Mat H = cv::getPerspectiveTransform(src, dst);
        cv::warpPerspective(markerBgr, canvas, H, canvas.size(), cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);

        VisionConfig cfg;
        cfg.imageWidth = 640;
        cfg.imageHeight = 480;
        cfg.cameraMatrix = K;
        cfg.distCoeffs = D;
        cfg.dictionaryName = "aruco_6x6_50";
        cfg.cornerRefinement = "subpix";
        cfg.mount = CameraMount::FrontWebcam;
        cfg.validTagId = 0;
        cfg.tagSizeM = 0.15f;

        TagPoseEstimator est;
        std::string err;
        require(est.configure(cfg, &err), "Rotated marker estimator configure failed");
        auto res = est.estimate(canvas, 1000, true, false);
        require(res.detected && res.orientationFrd.valid && res.targetFrd.hasOrientation,
                "Rotated marker must return valid orientation");
        require(approxD(res.orientationFrd.rollDeg, 0.0, 3.0) &&
                    approxD(res.orientationFrd.pitchDeg, 0.0, 3.0) &&
                    approxD(res.orientationFrd.yawDeg, +25.0, 3.0),
                "Rotated synthetic marker RPY mismatch (expected ~0, 0, +25 deg)");
    }

    // 4. Gimbal lock (pitch = +90 deg) & NaN/Inf guards
    {
        const cv::Mat R_gl = makeRzyx(0.0, 90.0, 20.0);
        const auto eGl = CalibrationMetrics::rotationMatrixToEulerZYX(R_gl);
        require(eGl.valid && std::isfinite(eGl.rollDeg) && std::isfinite(eGl.pitchDeg) &&
                    std::isfinite(eGl.yawDeg) && approxD(eGl.pitchDeg, 90.0, 1e-3),
                "Gimbal lock extraction must stay finite and valid");

        const double qnan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        require(!CalibrationMetrics::markerRvecToBodyFRDEuler(cv::Vec3d(qnan, 0.0, 0.0)).valid,
                "NaN marker rvec must be invalid");
        require(!CalibrationMetrics::chessboardRvecToBodyFRDEuler(cv::Vec3d(0.0, inf, 0.0)).valid,
                "Inf chessboard rvec must be invalid");
    }
}

void testCameraInMarkerEstimator() {
    using precland::CameraInMarkerEstimator;

    static const cv::Mat R_b_c = (cv::Mat_<double>(3, 3) <<
        0.0, -1.0, 0.0,
        1.0,  0.0, 0.0,
        0.0,  0.0, 1.0);
    static const cv::Mat R_tfrd_t = (cv::Mat_<double>(3, 3) <<
        0.0, 1.0,  0.0,
        1.0, 0.0,  0.0,
        0.0, 0.0, -1.0);

    auto makeMarkerRvec = [&](double rDeg, double pDeg, double yDeg) {
        const cv::Mat R_b_tfrd = makeRzyx(rDeg, pDeg, yDeg);
        const cv::Mat R_c_t = R_b_c.t() * R_b_tfrd * R_tfrd_t;
        cv::Vec3d rvec{};
        cv::Rodrigues(R_c_t, rvec);
        return rvec;
    };

    // 1. Centered, upright, 0.80 m away -> cam in marker = (0, 0, 0.80, yaw=0)
    {
        const auto p = CameraInMarkerEstimator::compute(makeMarkerRvec(0, 0, 0), cv::Vec3d(0.0, 0.0, 0.80));
        require(p.valid && approxD(p.xNorthM, 0.0, 1e-4) && approxD(p.yEastM, 0.0, 1e-4) &&
                    approxD(p.zHeightM, 0.80, 1e-4) && approxD(p.yawDeg, 0.0, 1e-3),
                "Centered CameraInMarker pose mismatch");
    }

    // 2. Marker appears right (+0.20m) & up (-0.10m) in camera => cam is West (-0.20m) & South (-0.10m) of marker
    {
        const auto p = CameraInMarkerEstimator::compute(makeMarkerRvec(0, 0, 0), cv::Vec3d(+0.20, -0.10, 1.00));
        require(p.valid && approxD(p.xNorthM, -0.10, 1e-4) && approxD(p.yEastM, -0.20, 1e-4) &&
                    approxD(p.zHeightM, 1.00, 1e-4),
                "Shifted CameraInMarker pose mismatch");
    }

    // 3. Camera sees marker rotated +90 deg CW => camera itself is rotated -90 deg CCW relative to marker
    // Marker at cam front (xFwd = +0.30, yRight = 0) => tvec = (0, -0.30, 1.00)
    // Camera facing West (-Y_M) with marker ahead => camera is East (+0.30m) of marker
    {
        const auto p = CameraInMarkerEstimator::compute(makeMarkerRvec(0, 0, +90.0), cv::Vec3d(0.0, -0.30, 1.00));
        require(p.valid && approxD(p.yawDeg, -90.0, 1e-3) &&
                    approxD(p.xNorthM, 0.0, 1e-4) && approxD(p.yEastM, +0.30, 1e-4),
                "Rotated +90 deg CameraInMarker pose mismatch");
    }

    // 4. IPPE Roll-flip immunity: 4-DoF pose stays unchanged under 30 deg Roll flip, while full 6-DoF shifts
    {
        const auto pClean = CameraInMarkerEstimator::compute(makeMarkerRvec(0.0, 0.0, 0.0), cv::Vec3d(0.0, 0.0, 1.50));
        const auto pFlip  = CameraInMarkerEstimator::compute(makeMarkerRvec(30.0, 0.0, 0.0), cv::Vec3d(0.0, 0.0, 1.50));
        require(pClean.valid && pFlip.valid, "Roll-flip poses must be valid");
        require(approxD(pFlip.xNorthM, pClean.xNorthM, 1e-6) &&
                    approxD(pFlip.yEastM, pClean.yEastM, 1e-6) &&
                    approxD(pFlip.zHeightM, pClean.zHeightM, 1e-6),
                "4-DoF CameraInMarker MUST be immune to IPPE Roll flip");
        require(std::fabs(pFlip.fullYEastM - pClean.fullYEastM) > 0.5,
                "Full 6-DoF inverse should expose lateral jump from Roll flip");
    }
}

void testYawAlignHelper() {
    using precland::TagDetectionResult;
    using precland::YawAlignConfig;
    using precland::YawAlignHelper;

    YawAlignConfig cfg;
    cfg.maxReprojPx = 1.0;
    cfg.emaAlpha = 1.0; // phản ứng tức thì cho unit test
    cfg.toleranceDeg = 3.0;
    cfg.requiredStableTicks = 3;

    YawAlignHelper helper(cfg);
    TagDetectionResult det;
    det.detected = true;
    det.reprojErrorPx = 0.4;
    det.orientationFrd.valid = true;
    det.orientationFrd.yawDeg = 20.0;
    det.orientationFrd.yawRad = 20.0 * M_PI / 180.0;

    // 1. Frame chất lượng tốt -> cập nhật targetDroneYaw = droneYaw + markerYaw
    auto s = helper.update(det, 170.0 * M_PI / 180.0);
    // 170 + 20 = 190 -> wrap thành -170 deg
    require(s.hasMeasurement && !s.aligned &&
                approxD(s.targetDroneYawRad * 180.0 / M_PI, -170.0, 1e-3),
            "YawAlignHelper wrap-around mismatch");

    // 2. Cổng reproj loại frame xấu (giữ nguyên target cũ, không aligned)
    TagDetectionResult bad = det;
    bad.reprojErrorPx = 2.5;
    bad.orientationFrd.yawDeg = 1.0;
    bad.orientationFrd.yawRad = 1.0 * M_PI / 180.0;
    s = helper.update(bad, 0.0);
    require(s.hasMeasurement && !s.aligned &&
                approxD(s.targetDroneYawRad * 180.0 / M_PI, -170.0, 1e-3),
            "YawAlignHelper must reject high reproj frames");

    // 3. Hội tụ sau đủ 3 tick trong ngưỡng tolerance
    det.orientationFrd.yawDeg = 1.5;
    det.orientationFrd.yawRad = 1.5 * M_PI / 180.0;
    helper.update(det, 0.0);
    helper.update(det, 0.0);
    s = helper.update(det, 0.0);
    require(s.aligned && s.stableTicks == 3, "YawAlignHelper failed to mark aligned");
}

void testWebcamMirrorController() {
    using precland::TagDetectionResult;
    using precland::WebcamMirrorConfig;
    using precland::WebcamMirrorController;

    WebcamMirrorConfig cfg;
    cfg.xyScale = 5.0;
    cfg.zScale = 3.0;
    cfg.refCamZ_m = 0.70;
    cfg.baseAltM = 3.0;
    cfg.minAltM = 1.5;
    cfg.maxAltM = 8.0;
    cfg.maxRadiusM = 6.0;
    cfg.deadbandXY_m = 0.03;
    cfg.deadbandZ_m = 0.03;
    cfg.deadbandYawDeg = 2.0;
    cfg.maxReprojPx = 1.5;
    cfg.emaPosAlpha = 1.0; // tắt làm mượt để kiểm tra exact mapping & clamp
    cfg.emaYawAlpha = 1.0;

    WebcamMirrorController ctrl(cfg);

    static const cv::Mat R_b_c = (cv::Mat_<double>(3, 3) <<
        0.0, -1.0, 0.0,
        1.0,  0.0, 0.0,
        0.0,  0.0, 1.0);
    static const cv::Mat R_tfrd_t = (cv::Mat_<double>(3, 3) <<
        0.0, 1.0,  0.0,
        1.0, 0.0,  0.0,
        0.0, 0.0, -1.0);
    cv::Vec3d neutralRvec{};
    cv::Rodrigues(R_b_c.t() * R_tfrd_t, neutralRvec);

    // 1. Deadband quanh gốc -> giữ (0, 0, -3.0)
    TagDetectionResult det;
    det.detected = true;
    det.targetFrd.valid = true;
    det.reprojErrorPx = 0.3;
    det.rvec = neutralRvec;
    det.tvec = cv::Vec3d(0.01, -0.01, 0.71);
    auto sp = ctrl.update(det);
    require(sp.valid && !sp.holdingLastPose &&
                approx(sp.northM, 0.0f, 1e-3f) &&
                approx(sp.eastM, 0.0f, 1e-3f) &&
                approx(sp.downM, -3.0f, 1e-3f),
            "WebcamMirrorController deadband mismatch");

    // 2. Dịch cam sang Đông (+0.20m => marker x_c = -0.20m), lùi ra xa Z=1.20m (dz=+0.50m)
    det.tvec = cv::Vec3d(-0.20, 0.0, 1.20);
    sp = ctrl.update(det);
    require(sp.valid && !sp.holdingLastPose &&
                approx(sp.eastM, +1.0f, 1e-3f) &&
                approx(sp.downM, -4.5f, 1e-3f),
            "WebcamMirrorController scale mapping mismatch");

    // 3. Mất thẻ -> HOLD_LAST, tuyệt đối KHÔNG nhảy về (0, 0, 0)
    TagDetectionResult lost;
    lost.detected = false;
    auto spHold = ctrl.update(lost);
    require(spHold.valid && spHold.holdingLastPose &&
                approx(spHold.eastM, +1.0f, 1e-3f) &&
                approx(spHold.downM, -4.5f, 1e-3f),
            "WebcamMirrorController must HOLD_LAST when tag lost");

    // 4. Geofence: bán kính <= 6.0m và độ cao trong [1.5, 8.0]m
    det.tvec = cv::Vec3d(-3.0, -3.0, 5.0);
    sp = ctrl.update(det);
    require(std::hypot(sp.northM, sp.eastM) <= 6.01f &&
                (-sp.downM) <= 8.01f && (-sp.downM) >= 1.49f,
            "WebcamMirrorController geofence clamp failed");
}

void testMjpgFrameGuard() {
    using precland::MjpgCheckStatus;
    using precland::MjpgFrameGuard;

    auto makeFakeJpeg = [](uint8_t dqt0, bool includeEoi = true) {
        std::vector<uint8_t> buf(256, 0x11);
        buf[0] = 0xFF;
        buf[1] = 0xD8; // SOI
        buf[21] = 0xFF;
        buf[22] = 0xDB; // DQT
        buf[23] = 0x00;
        buf[24] = 0x43;
        buf[25] = 0x00; // table id
        buf[26] = dqt0; // DQT[0]
        if (includeEoi) {
            buf[254] = 0xFF;
            buf[255] = 0xD9; // EOI
        }
        return buf;
    };

    // 1. Frame cắt cụt (thiếu FF D9) -> Truncated
    {
        MjpgFrameGuard g;
        auto bad = makeFakeJpeg(8, false);
        require(g.inspectRawMjpg(bad.data(), bad.size()) == MjpgCheckStatus::Truncated,
                "Truncated JPEG without EOI must be dropped");
        require(g.droppedTruncated() == 1, "droppedTruncated counter mismatch");
    }

    // 2. Chuỗi dao động Sonix [8, 6, 6, 3, 8, 6, 6, 3] -> chỉ frame 3 bị lọc
    {
        MjpgFrameGuard g;
        const std::vector<uint8_t> seq = {8, 6, 6, 3, 8, 6, 6, 3};
        for (size_t i = 0; i < seq.size(); ++i) {
            auto f = makeFakeJpeg(seq[i], true);
            int dqtOut = -1;
            const auto st = g.inspectRawMjpg(f.data(), f.size(), &dqtOut);
            require(dqtOut == static_cast<int>(seq[i]), "DQT[0] parsing mismatch");
            const auto expected = (seq[i] == 3) ? MjpgCheckStatus::SonixDqtPlunge : MjpgCheckStatus::Ok;
            require(st == expected, "Sonix DQT plunge detection mismatch");
        }
        require(g.droppedDqtPlunge() == 2, "droppedDqtPlunge counter mismatch");
    }

    // 3. Chuỗi ổn định DQT[0] = [3, 3, 3, 3, 3] -> 100% Ok (không lọc nhầm cảnh đơn giản)
    {
        MjpgFrameGuard g;
        for (int i = 0; i < 5; ++i) {
            auto f = makeFakeJpeg(3, true);
            require(g.inspectRawMjpg(f.data(), f.size()) == MjpgCheckStatus::Ok,
                    "Steady low DQT[0]=3 must NOT be falsely dropped");
        }
        require(g.droppedDqtPlunge() == 0, "Steady DQT[0]=3 must have 0 drops");
    }

    // 4. Chuỗi Integrated Camera [10, 11, 13, 14, 15] -> 100% Ok
    {
        MjpgFrameGuard g;
        const std::vector<uint8_t> seq = {10, 11, 13, 14, 15};
        for (uint8_t q : seq) {
            auto f = makeFakeJpeg(q, true);
            require(g.inspectRawMjpg(f.data(), f.size()) == MjpgCheckStatus::Ok,
                    "Integrated camera DQT sequence must remain Ok");
        }
    }
}

} // namespace

int main() {
    using precland::FrameTransformer;
    using precland::TagPoseEstimator;
    using precland::VisionConfig;

    // ===== PHẦN A: Giữ nguyên toàn bộ 5 bài test gốc từ week6 VisionPipelineTest =====
    VisionConfig cfg;
    cfg.imageWidth = 800;
    cfg.imageHeight = 600;
    cfg.cameraMatrix = (cv::Mat_<double>(3, 3) <<
        400.0,   0.0, 400.0,
          0.0, 400.0, 300.0,
          0.0,   0.0,   1.0);
    cfg.distCoeffs = cv::Mat::zeros(1, 5, CV_64F);
    cfg.dictionaryName = "DICT_APRILTAG_36h11";
    cfg.validTagId = 0;
    cfg.tagSizeM = 0.40f;
    cfg.camOffsetXFrdM = 0.0f;
    cfg.camOffsetYFrdM = 0.0f;
    cfg.camOffsetZFrdM = 0.05f;

    TagPoseEstimator estimator;
    std::string err;
    require(estimator.configure(cfg, &err), "TagPoseEstimator configure failed");

    auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);

    // 1. Frame mất tag hoàn toàn
    {
        cv::Mat blank(600, 800, CV_8UC3, cv::Scalar(120, 120, 120));
        auto r = estimator.estimate(blank, 1000, false);
        require(!r.detected && r.rejectedWrongIdCount == 0, "Blank frame must not detect tag");
    }

    // 2. Frame chỉ có tag sai ID = 7 => phải từ chối
    {
        cv::Mat img(600, 800, CV_8UC3, cv::Scalar(200, 200, 200));
        drawSyntheticTag(img, dict, 7, cfg.cameraMatrix, 0.0f, 0.0f, 2.5f, 0.40f);
        auto r = estimator.estimate(img, 2000, false);
        require(!r.detected && r.rejectedWrongIdCount == 1, "Distractor ID=7 only must be rejected");
    }

    // 3. Frame có đồng thời tag đúng ID = 0 và tag nhiễu ID = 7
    {
        cv::Mat img(600, 800, CV_8UC3, cv::Scalar(200, 200, 200));
        drawSyntheticTag(img, dict, 0, cfg.cameraMatrix, +0.60f, -0.50f, 2.50f, 0.40f);
        drawSyntheticTag(img, dict, 7, cfg.cameraMatrix, -0.70f, +0.40f, 2.50f, 0.32f);
        auto r = estimator.estimate(img, 3000, false);
        require(r.detected && r.validTagId == 0 && r.rejectedWrongIdCount == 1, "Dual tag filtering failed");
        require(approx(r.targetFrd.xFwdM, +0.50f, 0.03f), "X_FRD sign/value mismatch (Forward)");
        require(approx(r.targetFrd.yRightM, +0.60f, 0.03f), "Y_FRD sign/value mismatch (Right)");
        std::cout << "DBG CAM=" << r.poseCam.xCamM << "," << r.poseCam.yCamM << "," << r.poseCam.zCamM
                  << " FRD=" << r.targetFrd.xFwdM << "," << r.targetFrd.yRightM << "," << r.targetFrd.zDownM
                  << std::endl;
        require(approx(r.targetFrd.zDownM, +2.55f, 0.03f), "Z_FRD value mismatch (with +0.05m offset)");
    }

    // 4. Kiểm tra trực tiếp 4 hướng trong FrameTransformer (Downward)
    {
        auto tfFwd   = FrameTransformer::cameraToBodyFRD({true,  0.0f, -1.5f, 3.0f, 0}, 0, 0, 0.05f);
        auto tfBack  = FrameTransformer::cameraToBodyFRD({true,  0.0f, +1.5f, 3.0f, 0}, 0, 0, 0.05f);
        auto tfRight = FrameTransformer::cameraToBodyFRD({true, +1.5f,  0.0f, 3.0f, 0}, 0, 0, 0.05f);
        auto tfLeft  = FrameTransformer::cameraToBodyFRD({true, -1.5f,  0.0f, 3.0f, 0}, 0, 0, 0.05f);
        require(tfFwd.xFwdM > 1.4f && tfBack.xFwdM < -1.4f && tfRight.yRightM > 1.4f && tfLeft.yRightM < -1.4f,
                "FrameTransformer 4-direction signs mismatch");
    }

    // 5. Kiểm tra Bàn đáp Đa tỉ lệ 2 cấp (ID=0 0.40m tâm (0,0) + ID=1 1.60m tại East=-1.30m)
    {
        VisionConfig multiCfg = cfg;
        multiCfg.validTags = {
            {0, 0.40f, 0.00f, 0.00f},
            {1, 1.60f, +1.30f, 0.00f}
        };
        TagPoseEstimator multiEst;
        require(multiEst.configure(multiCfg, &err), "Multi-scale TagPoseEstimator configure failed");

        {
            cv::Mat img(600, 800, CV_8UC3, cv::Scalar(200, 200, 200));
            drawSyntheticTag(img, dict, 1, cfg.cameraMatrix, -1.30f, +1.50f, 25.0f, 1.60f);
            auto r = multiEst.estimate(img, 5000, false);
            std::cout << "DBG 25M ID=" << r.validTagId
                      << " FRD=" << r.targetFrd.xFwdM << "," << r.targetFrd.yRightM << "," << r.targetFrd.zDownM
                      << std::endl;
            require(r.detected && r.validTagId == 1, "25m coarse tag ID=1 must be detected");
            require(approx(r.targetFrd.xFwdM, -1.50f, 0.15f), "25m ID=1 X_FRD offset mismatch");
            require(approx(r.targetFrd.yRightM, 0.00f, 0.15f), "25m ID=1 Y_FRD bullseye compensation mismatch");
            require(approx(r.targetFrd.zDownM, 25.05f, 1.50f), "25m ID=1 Z_FRD depth mismatch");
        }

        {
            cv::Mat img(600, 800, CV_8UC3, cv::Scalar(200, 200, 200));
            drawSyntheticTag(img, dict, 1, cfg.cameraMatrix, -1.30f, 0.00f, 5.0f, 1.60f);
            drawSyntheticTag(img, dict, 0, cfg.cameraMatrix, 0.00f, 0.00f, 5.0f, 0.40f);
            drawSyntheticTag(img, dict, 7, cfg.cameraMatrix, +1.20f, -1.20f, 5.0f, 0.32f);
            auto r = multiEst.estimate(img, 6000, false);
            require(r.detected && r.validTagId == 0 && r.rejectedWrongIdCount == 1,
                    "5m handover must prioritize ID=0 over ID=1 and reject ID=7");
        }
    }

    // ===== PHẦN B: Test mở rộng cho week7 (Calib, Webcam, RPY, A & B1) =====
    testYamlCalibrationLoader();
    testWebcamFrameTransformAndGuards();
    testWebcamMultiDictionaryAndMirrorInvariance();
    testCalibrationMetricsAndReproj();
    testRotationAnglesCalculation();
    testCameraInMarkerEstimator();
    testYawAlignHelper();
    testWebcamMirrorController();
    testMjpgFrameGuard();

    std::cout << "[PASS] VisionPipelineTest: Toàn bộ test tuần 6 + YamlCalibrationLoader + "
                 "Webcam Optical->BODY_FRD + ArUco 6x6/4x4 + Mirror Invariance đều PASS!"
              << std::endl;
    return 0;
}
