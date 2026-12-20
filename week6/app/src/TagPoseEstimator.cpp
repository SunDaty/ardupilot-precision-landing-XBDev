#include "TagPoseEstimator.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdio>
#include <vector>

namespace precland {

bool TagPoseEstimator::resolveDictionary(const std::string &name, cv::aruco::PREDEFINED_DICTIONARY_NAME &outId) {
    if (name == "DICT_APRILTAG_36h11") {
        outId = cv::aruco::DICT_APRILTAG_36h11;
        return true;
    }
    if (name == "DICT_APRILTAG_36h10") {
        outId = cv::aruco::DICT_APRILTAG_36h10;
        return true;
    }
    if (name == "DICT_4X4_50") {
        outId = cv::aruco::DICT_4X4_50;
        return true;
    }
    if (name == "DICT_5X5_50") {
        outId = cv::aruco::DICT_5X5_50;
        return true;
    }
    if (name == "DICT_6X6_250") {
        outId = cv::aruco::DICT_6X6_250;
        return true;
    }
    return false;
}

bool TagPoseEstimator::loadConfig(const std::string &yamlPath, std::string *errOut) {
    cv::FileStorage fs(yamlPath, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        if (errOut) {
            *errOut = "Không thể mở file cấu hình YAML: " + yamlPath;
        }
        return false;
    }

    VisionConfig cfg;
    fs["image_width"] >> cfg.imageWidth;
    fs["image_height"] >> cfg.imageHeight;
    fs["camera_matrix"] >> cfg.cameraMatrix;
    fs["dist_coeffs"] >> cfg.distCoeffs;
    fs["dictionary"] >> cfg.dictionaryName;
    fs["valid_tag_id"] >> cfg.validTagId;
    fs["tag_size_m"] >> cfg.tagSizeM;
    if (!fs["cam_offset_x_frd_m"].empty()) fs["cam_offset_x_frd_m"] >> cfg.camOffsetXFrdM;
    if (!fs["cam_offset_y_frd_m"].empty()) fs["cam_offset_y_frd_m"] >> cfg.camOffsetYFrdM;
    if (!fs["cam_offset_z_frd_m"].empty()) fs["cam_offset_z_frd_m"] >> cfg.camOffsetZFrdM;
    if (!fs["gz_camera_topic"].empty()) fs["gz_camera_topic"] >> cfg.gzCameraTopic;

    return configure(cfg, errOut);
}

bool TagPoseEstimator::configure(const VisionConfig &cfg, std::string *errOut) {
    if (cfg.cameraMatrix.empty() || cfg.cameraMatrix.rows != 3 || cfg.cameraMatrix.cols != 3) {
        if (errOut) {
            *errOut = "Ma trận camera_matrix (K) phải có kích thước 3x3.";
        }
        return false;
    }
    if (cfg.tagSizeM <= 0.0f) {
        if (errOut) {
            *errOut = "tag_size_m phải lớn hơn 0.";
        }
        return false;
    }

    cv::aruco::PREDEFINED_DICTIONARY_NAME dictId{};
    if (!resolveDictionary(cfg.dictionaryName, dictId)) {
        if (errOut) {
            *errOut = "Từ điển marker không được hỗ trợ: " + cfg.dictionaryName;
        }
        return false;
    }

    m_cfg = cfg;
    m_cfg.cameraMatrix = cfg.cameraMatrix.clone();
    m_cfg.distCoeffs = cfg.distCoeffs.empty()
                           ? cv::Mat::zeros(1, 5, CV_64F)
                           : cfg.distCoeffs.clone();

    m_dictionary = cv::aruco::getPredefinedDictionary(dictId);
    m_detectorParams = cv::aruco::DetectorParameters::create();
    // Dùng CORNER_REFINE_APRILTAG (AprilTag2 quad detector) cho DICT_APRILTAG_36h11 trên OpenCV 4.5.4
    // (đạt 100/100 frame trên video mẫu thay vì 62/100 như SUBPIX) và hỗ trợ tag nhỏ ở độ cao lớn
    m_detectorParams->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
    m_detectorParams->minMarkerPerimeterRate = 0.015;
    m_ready = true;
    return true;
}

TagDetectionResult TagPoseEstimator::estimate(
    const cv::Mat &bgrFrame,
    uint64_t timestampUsec,
    bool drawOverlay) const {
    TagDetectionResult res;
    if (!m_ready || bgrFrame.empty()) {
        return res;
    }

    if (drawOverlay) {
        res.debugImage = bgrFrame.clone();
    }

    cv::Mat gray;
    if (bgrFrame.channels() == 3) {
        cv::cvtColor(bgrFrame, gray, cv::COLOR_BGR2GRAY);
    } else if (bgrFrame.channels() == 4) {
        cv::cvtColor(bgrFrame, gray, cv::COLOR_BGRA2GRAY);
    } else {
        gray = bgrFrame;
    }

    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<std::vector<cv::Point2f>> rejected;
    cv::aruco::detectMarkers(gray, m_dictionary, corners, ids, m_detectorParams, rejected);

    res.totalMarkersSeen = static_cast<int>(ids.size());

    // Thứ tự 4 đỉnh 3D chuẩn bắt buộc của cv::SOLVEPNP_IPPE_SQUARE (đã đối chiếu calib3d.hpp):
    //   point 0: [-L/2,  L/2, 0] (top-left)
    //   point 1: [ L/2,  L/2, 0] (top-right)
    //   point 2: [ L/2, -L/2, 0] (bottom-right)
    //   point 3: [-L/2, -L/2, 0] (bottom-left)
    const float h = m_cfg.tagSizeM * 0.5f;
    const std::vector<cv::Point3f> objPts = {
        cv::Point3f(-h,  h, 0.0f),
        cv::Point3f( h,  h, 0.0f),
        cv::Point3f( h, -h, 0.0f),
        cv::Point3f(-h, -h, 0.0f)
    };

    for (size_t i = 0; i < ids.size(); ++i) {
        const int id = ids[i];
        const auto &c = corners[i];

        if (id != m_cfg.validTagId) {
            ++res.rejectedWrongIdCount;
            if (drawOverlay) {
                for (int k = 0; k < 4; ++k) {
                    cv::line(res.debugImage, c[k], c[(k + 1) % 4], cv::Scalar(0, 0, 255), 2);
                }
                cv::line(res.debugImage, c[0], c[2], cv::Scalar(0, 0, 255), 2);
                cv::line(res.debugImage, c[1], c[3], cv::Scalar(0, 0, 255), 2);
                const cv::Point2f lblPt = c[0] + cv::Point2f(0.0f, -8.0f);
                cv::putText(res.debugImage,
                            "IGNORED ID=" + std::to_string(id),
                            lblPt,
                            cv::FONT_HERSHEY_SIMPLEX,
                            0.55,
                            cv::Scalar(0, 0, 255),
                            2);
            }
            continue;
        }

        // Đã tìm thấy tag hợp lệ (id == valid_tag_id): giải solvePnP để ước lượng tọa độ 3D
        if (!res.detected) {
            cv::Vec3d rvec{}, tvec{};
            const bool ok = cv::solvePnP(
                objPts,
                c,
                m_cfg.cameraMatrix,
                m_cfg.distCoeffs,
                rvec,
                tvec,
                false,
                cv::SOLVEPNP_IPPE_SQUARE);

            if (ok && tvec[2] > 0.05) {
                res.detected = true;
                res.validTagId = id;
                res.rvec = rvec;
                res.tvec = tvec;

                res.poseCam.valid = true;
                res.poseCam.xCamM = static_cast<float>(tvec[0]);
                res.poseCam.yCamM = static_cast<float>(tvec[1]);
                res.poseCam.zCamM = static_cast<float>(tvec[2]);
                res.poseCam.timestampUsec = timestampUsec;

                res.targetFrd = FrameTransformer::cameraToBodyFRD(
                    res.poseCam,
                    m_cfg.camOffsetXFrdM,
                    m_cfg.camOffsetYFrdM,
                    m_cfg.camOffsetZFrdM);

                if (drawOverlay) {
                    for (int k = 0; k < 4; ++k) {
                        cv::line(res.debugImage, c[k], c[(k + 1) % 4], cv::Scalar(0, 255, 0), 3);
                    }
                    cv::drawFrameAxes(
                        res.debugImage,
                        m_cfg.cameraMatrix,
                        m_cfg.distCoeffs,
                        rvec,
                        tvec,
                        m_cfg.tagSizeM * 0.5f,
                        2);
                    const cv::Point2f center = (c[0] + c[1] + c[2] + c[3]) * 0.25f;
                    cv::circle(res.debugImage, center, 4, cv::Scalar(0, 255, 255), -1);
                    cv::putText(res.debugImage,
                                "VALID ID=" + std::to_string(id),
                                c[0] + cv::Point2f(0.0f, -10.0f),
                                cv::FONT_HERSHEY_SIMPLEX,
                                0.65,
                                cv::Scalar(0, 255, 0),
                                2);
                }
            }
        }
    }

    if (drawOverlay) {
        // Vẽ tâm khung ảnh (chữ thập màu vàng) làm mốc tham chiếu
        const int cx = res.debugImage.cols / 2;
        const int cy = res.debugImage.rows / 2;
        cv::line(res.debugImage, cv::Point(cx - 12, cy), cv::Point(cx + 12, cy), cv::Scalar(0, 255, 255), 1);
        cv::line(res.debugImage, cv::Point(cx, cy - 12), cv::Point(cx, cy + 12), cv::Scalar(0, 255, 255), 1);

        // Nền HUD bán trong suốt góc trên trái
        cv::rectangle(res.debugImage, cv::Rect(10, 10, 560, 82), cv::Scalar(20, 20, 20), -1);
        char line1[128];
        char line2[128];
        char line3[128];
        std::snprintf(line1, sizeof(line1), "Dict: %s | Valid ID=%d | Ignored wrong IDs: %d",
                      m_cfg.dictionaryName.c_str(), m_cfg.validTagId, res.rejectedWrongIdCount);
        if (res.detected && res.targetFrd.valid) {
            std::snprintf(line2, sizeof(line2), "CAM (m): X=%.2f  Y=%.2f  Z=%.2f",
                          res.poseCam.xCamM, res.poseCam.yCamM, res.poseCam.zCamM);
            std::snprintf(line3, sizeof(line3), "BODY_FRD (m): Fwd=%.2f  Right=%.2f  Down=%.2f  Dist=%.2f",
                          res.targetFrd.xFwdM, res.targetFrd.yRightM, res.targetFrd.zDownM, res.targetFrd.distanceM);
            cv::putText(res.debugImage, line1, cv::Point(20, 32), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(220, 220, 220), 1);
            cv::putText(res.debugImage, line2, cv::Point(20, 56), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(180, 255, 180), 1);
            cv::putText(res.debugImage, line3, cv::Point(20, 80), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(0, 255, 0), 1);
        } else {
            std::snprintf(line2, sizeof(line2), "STATUS: NO VALID TAG (LANDING_TARGET NOT SENT)");
            std::snprintf(line3, sizeof(line3), "Total markers seen: %d", res.totalMarkersSeen);
            cv::putText(res.debugImage, line1, cv::Point(20, 32), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(220, 220, 220), 1);
            cv::putText(res.debugImage, line2, cv::Point(20, 56), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(0, 120, 255), 1);
            cv::putText(res.debugImage, line3, cv::Point(20, 80), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(180, 180, 180), 1);
        }
    }

    return res;
}

} // namespace precland
