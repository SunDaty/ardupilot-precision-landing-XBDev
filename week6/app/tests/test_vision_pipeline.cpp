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
    float tagSizeM,
    float yawEnuDeg = 0.0f) {
    cv::Mat markerGray, markerBgr;
    cv::aruco::drawMarker(dict, id, 320, markerGray, 1);
    cv::cvtColor(markerGray, markerBgr, cv::COLOR_GRAY2BGR);

    const float h = tagSizeM * 0.5f;
    const double fx = K.at<double>(0, 0);
    const double fy = K.at<double>(1, 1);
    const double cx = K.at<double>(0, 2);
    const double cy = K.at<double>(1, 2);

    const double a = static_cast<double>(yawEnuDeg) * M_PI / 180.0;
    const double ca = std::cos(a);
    const double sa = std::sin(a);
    const std::vector<cv::Point2f> local2d = {
        {-h, -h}, {h, -h}, {h, h}, {-h, h}
    };
    std::vector<cv::Point3f> c3d;
    for (const auto &q : local2d) {
        const float rx = static_cast<float>(ca * q.x + sa * q.y);
        const float ry = static_cast<float>(-sa * q.x + ca * q.y);
        c3d.emplace_back(xCamM + rx, yCamM + ry, zCamM);
    }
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

    // 5. Kiểm tra Bàn đáp Đa tỉ lệ 2 cấp (ID=0 0.40m tâm (0,0) + ID=1 1.60m tại East=-1.30m)
    {
        VisionConfig multiCfg = cfg;
        multiCfg.validTags = {
            {0, 0.40f, 0.00f, 0.00f},
            {1, 1.60f, +1.30f, 0.00f}
        };
        TagPoseEstimator multiEst;
        require(multiEst.configure(multiCfg, &err), "Multi-scale TagPoseEstimator configure failed");

        // 5a. Ở độ cao 25.0 m chỉ thấy ID=1 (1.60 m = 25.6 px): bù offset East=+1.30m về tâm đáp (0,0)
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

        // 5b. Ở độ cao giao thoa 5.0 m thấy cả ID=0, ID=1 và ID=7: ưu tiên ID=0 và loại ID=7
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

    // 6. Kiểm tra trích xuất góc lệch Yaw của tag (+30° CCW và -45° CW trong ENU)
    {
        constexpr float kRadToDeg = 180.0f / static_cast<float>(M_PI);

        cv::Mat img30(600, 800, CV_8UC3, cv::Scalar(200, 200, 200));
        drawSyntheticTag(img30, dict, 0, cfg.cameraMatrix, 0.0f, 0.0f, 4.0f, 0.40f, +30.0f);
        auto r30 = estimator.estimate(img30, 7000, false);
        const float err30Deg = r30.tagYawErrRad * kRadToDeg;
        std::cout << "DBG YAW +30 ENU -> TagYawErr=" << err30Deg << " deg" << std::endl;
        require(r30.detected && r30.hasTagYaw && approx(err30Deg, -30.0f, 1.5f),
                "Yaw +30 deg ENU must yield TagYawErr ~ -30 deg (turn left CCW)");

        cv::Mat imgM45(600, 800, CV_8UC3, cv::Scalar(200, 200, 200));
        drawSyntheticTag(imgM45, dict, 0, cfg.cameraMatrix, 0.0f, 0.0f, 4.0f, 0.40f, -45.0f);
        auto rM45 = estimator.estimate(imgM45, 8000, false);
        const float errM45Deg = rM45.tagYawErrRad * kRadToDeg;
        std::cout << "DBG YAW -45 ENU -> TagYawErr=" << errM45Deg << " deg" << std::endl;
        require(rM45.detected && rM45.hasTagYaw && approx(errM45Deg, +45.0f, 1.5f),
                "Yaw -45 deg ENU must yield TagYawErr ~ +45 deg (turn right CW)");
    }

    std::cout << "[PASS] VisionPipelineTest: Lọc mất tag, lọc ID=7, solvePnP IPPE_SQUARE, đổi trục Camera->BODY_FRD, bàn đáp Đa tỉ lệ 25m và trích xuất góc Yaw đều PASS!" << std::endl;
    return 0;
}
