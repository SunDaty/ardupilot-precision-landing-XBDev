#include "FrameTransformer.h"
#include "TagPoseEstimator.h"

#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace {

bool approx(float a, float b, float eps = 0.03f) {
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

} // namespace

int main() {
    using precland::FrameTransformer;
    using precland::PoseCam;
    using precland::TagPoseEstimator;
    using precland::VisionConfig;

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
        // ID=0 ở nửa TRÊN ảnh (y_c = -0.50m => PHÍA TRƯỚC mũi Drone X_FRD = +0.50m)
        // và nửa PHẢI ảnh (x_c = +0.60m => BÊN PHẢI cánh Drone Y_FRD = +0.60m)
        drawSyntheticTag(img, dict, 0, cfg.cameraMatrix, +0.60f, -0.50f, 2.50f, 0.40f);
        drawSyntheticTag(img, dict, 7, cfg.cameraMatrix, -0.70f, +0.40f, 2.50f, 0.32f);
        auto r = estimator.estimate(img, 3000, false);
        require(r.detected && r.validTagId == 0 && r.rejectedWrongIdCount == 1, "Dual tag filtering failed");
        require(approx(r.targetFrd.xFwdM, +0.50f, 0.03f), "X_FRD sign/value mismatch (Forward)");
        require(approx(r.targetFrd.yRightM, +0.60f, 0.03f), "Y_FRD sign/value mismatch (Right)");
        std::cout << "DBG CAM=" << r.poseCam.xCamM << "," << r.poseCam.yCamM << "," << r.poseCam.zCamM << " FRD=" << r.targetFrd.xFwdM << "," << r.targetFrd.yRightM << "," << r.targetFrd.zDownM << std::endl; require(approx(r.targetFrd.zDownM, +2.55f, 0.03f), "Z_FRD value mismatch (with +0.05m offset)");
    }

    // 4. Kiểm tra trực tiếp 4 hướng trong FrameTransformer
    {
        auto tfFwd   = FrameTransformer::cameraToBodyFRD({true,  0.0f, -1.5f, 3.0f, 0}, 0, 0, 0.05f);
        auto tfBack  = FrameTransformer::cameraToBodyFRD({true,  0.0f, +1.5f, 3.0f, 0}, 0, 0, 0.05f);
        auto tfRight = FrameTransformer::cameraToBodyFRD({true, +1.5f,  0.0f, 3.0f, 0}, 0, 0, 0.05f);
        auto tfLeft  = FrameTransformer::cameraToBodyFRD({true, -1.5f,  0.0f, 3.0f, 0}, 0, 0, 0.05f);
        require(tfFwd.xFwdM > 1.4f && tfBack.xFwdM < -1.4f && tfRight.yRightM > 1.4f && tfLeft.yRightM < -1.4f,
                "FrameTransformer 4-direction signs mismatch");
    }

    std::cout << "[PASS] VisionPipelineTest: Lọc mất tag, lọc ID=7, solvePnP IPPE_SQUARE và đổi trục Camera->BODY_FRD đều đạt sai số < 0.03 m!" << std::endl;
    return 0;
}
