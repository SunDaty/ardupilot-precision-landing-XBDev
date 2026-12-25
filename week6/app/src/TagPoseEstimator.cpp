#include "TagPoseEstimator.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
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
    if (!fs["valid_tag_id"].empty()) fs["valid_tag_id"] >> cfg.validTagId;
    if (!fs["tag_size_m"].empty()) fs["tag_size_m"] >> cfg.tagSizeM;

    const cv::FileNode tagsNode = fs["valid_tags"];
    if (!tagsNode.empty() && tagsNode.isSeq()) {
        for (const auto &item : tagsNode) {
            ValidTagSpec spec;
            item["id"] >> spec.id;
            item["size_m"] >> spec.sizeM;
            if (!item["bullseye_offset_east_m"].empty()) {
                item["bullseye_offset_east_m"] >> spec.bullseyeOffsetEastM;
            }
            if (!item["bullseye_offset_north_m"].empty()) {
                item["bullseye_offset_north_m"] >> spec.bullseyeOffsetNorthM;
            }
            cfg.validTags.push_back(spec);
        }
        if (!cfg.validTags.empty()) {
            cfg.validTagId = cfg.validTags.front().id;
            cfg.tagSizeM = cfg.validTags.front().sizeM;
        }
    }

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

    std::vector<ValidTagSpec> tags = cfg.validTags;
    if (tags.empty()) {
        tags.push_back(ValidTagSpec{cfg.validTagId, cfg.tagSizeM, 0.0f, 0.0f});
    }
    for (const auto &spec : tags) {
        if (spec.sizeM <= 0.0f) {
            if (errOut) {
                *errOut = "size_m / tag_size_m phải lớn hơn 0.";
            }
            return false;
        }
    }

    cv::aruco::PREDEFINED_DICTIONARY_NAME dictId{};
    if (!resolveDictionary(cfg.dictionaryName, dictId)) {
        if (errOut) {
            *errOut = "Từ điển marker không được hỗ trợ: " + cfg.dictionaryName;
        }
        return false;
    }

    m_cfg = cfg;
    m_cfg.validTags = std::move(tags);
    m_cfg.validTagId = m_cfg.validTags.front().id;
    m_cfg.tagSizeM = m_cfg.validTags.front().sizeM;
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

    auto findPriority = [this](int id) -> int {
        for (size_t idx = 0; idx < m_cfg.validTags.size(); ++idx) {
            if (m_cfg.validTags[idx].id == id) {
                return static_cast<int>(idx);
            }
        }
        return -1;
    };

    int bestMarkerIdx = -1;
    int bestPriority = -1;

    for (size_t i = 0; i < ids.size(); ++i) {
        const int id = ids[i];
        const auto &c = corners[i];
        const int prio = findPriority(id);

        if (prio < 0) {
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

        if (bestMarkerIdx < 0 || prio < bestPriority) {
            bestMarkerIdx = static_cast<int>(i);
            bestPriority = prio;
        }
    }

    if (bestMarkerIdx >= 0) {
        const ValidTagSpec &spec = m_cfg.validTags[static_cast<size_t>(bestPriority)];
        const auto &c = corners[static_cast<size_t>(bestMarkerIdx)];

        // Vẽ khung xanh ngọc mờ cho các tag hợp lệ phụ (khi thấy cả ID=0 và ID=1 cùng lúc)
        if (drawOverlay) {
            for (size_t i = 0; i < ids.size(); ++i) {
                if (static_cast<int>(i) == bestMarkerIdx) continue;
                if (findPriority(ids[i]) >= 0) {
                    const auto &sc = corners[i];
                    for (int k = 0; k < 4; ++k) {
                        cv::line(res.debugImage, sc[k], sc[(k + 1) % 4], cv::Scalar(255, 220, 0), 2);
                    }
                    cv::putText(res.debugImage,
                                "STDBY ID=" + std::to_string(ids[i]),
                                sc[0] + cv::Point2f(0.0f, -8.0f),
                                cv::FONT_HERSHEY_SIMPLEX,
                                0.50,
                                cv::Scalar(255, 220, 0),
                                1);
                }
            }
        }

        // Thứ tự 4 đỉnh 3D chuẩn bắt buộc của cv::SOLVEPNP_IPPE_SQUARE (calib3d.hpp):
        //   TL: [-h, +h, 0], TR: [+h, +h, 0], BR: [+h, -h, 0], BL: [-h, -h, 0]
        const float h = spec.sizeM * 0.5f;
        const std::vector<cv::Point3f> objPts = {
            cv::Point3f(-h,  h, 0.0f),
            cv::Point3f( h,  h, 0.0f),
            cv::Point3f( h, -h, 0.0f),
            cv::Point3f(-h, -h, 0.0f)
        };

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
            cv::Mat R;
            cv::Rodrigues(rvec, R);

            const bool hasOffset = (std::fabs(spec.bullseyeOffsetEastM) > 1e-6f) ||
                                   (std::fabs(spec.bullseyeOffsetNorthM) > 1e-6f);
            cv::Vec3d bullseyeCam = tvec;
            if (hasOffset) {
                const cv::Vec3d offsetTag(spec.bullseyeOffsetEastM, spec.bullseyeOffsetNorthM, 0.0);
                const cv::Mat pCam = R * cv::Mat(offsetTag) + cv::Mat(tvec);
                bullseyeCam = cv::Vec3d(
                    pCam.at<double>(0),
                    pCam.at<double>(1),
                    pCam.at<double>(2));
            }

            if (bullseyeCam[2] > 0.05) {
                res.detected = true;
                res.validTagId = spec.id;
                res.rvec = rvec;
                res.tvec = bullseyeCam;

                // Cột thứ 2 của R là vector đơn vị trục +Y_tag (cạnh trên AprilTag) trong Camera Optical (+X phải, +Y xuống).
                // Đổi sang BODY_FRD (+X_Fwd = -Y_cam, +Y_Right = +X_cam): góc > 0 nghĩa là tag lệch phải (CW).
                const double uFwd = -R.at<double>(1, 1);
                const double uRight = R.at<double>(0, 1);
                res.hasTagYaw = true;
                res.tagYawErrRad = static_cast<float>(std::atan2(uRight, uFwd));

                res.poseCam.valid = true;
                res.poseCam.xCamM = static_cast<float>(bullseyeCam[0]);
                res.poseCam.yCamM = static_cast<float>(bullseyeCam[1]);
                res.poseCam.zCamM = static_cast<float>(bullseyeCam[2]);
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
                        spec.sizeM * 0.5f,
                        2);
                    const cv::Point2f center = (c[0] + c[1] + c[2] + c[3]) * 0.25f;
                    cv::circle(res.debugImage, center, 4, cv::Scalar(0, 255, 255), -1);

                    std::string tagLbl = "VALID ID=" + std::to_string(spec.id);
                    if (hasOffset) {
                        tagLbl += " -> PAD(0,0)";
                        const double fx = m_cfg.cameraMatrix.at<double>(0, 0);
                        const double fy = m_cfg.cameraMatrix.at<double>(1, 1);
                        const double cxImg = m_cfg.cameraMatrix.at<double>(0, 2);
                        const double cyImg = m_cfg.cameraMatrix.at<double>(1, 2);
                        const cv::Point2f padPx(
                            static_cast<float>(fx * bullseyeCam[0] / bullseyeCam[2] + cxImg),
                            static_cast<float>(fy * bullseyeCam[1] / bullseyeCam[2] + cyImg));
                        cv::line(res.debugImage, center, padPx, cv::Scalar(255, 0, 255), 2);
                        cv::circle(res.debugImage, padPx, 6, cv::Scalar(255, 0, 255), -1);
                        cv::putText(res.debugImage, "PAD(0,0)", padPx + cv::Point2f(8.0f, 4.0f),
                                    cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(255, 0, 255), 2);
                    }
                    cv::putText(res.debugImage,
                                tagLbl,
                                c[0] + cv::Point2f(0.0f, -10.0f),
                                cv::FONT_HERSHEY_SIMPLEX,
                                0.60,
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

        // Nền HUD góc trên trái
        cv::rectangle(res.debugImage, cv::Rect(10, 10, 620, 82), cv::Scalar(20, 20, 20), -1);
        char line1[128];
        char line2[128];
        char line3[128];
        if (res.detected) {
            std::snprintf(line1, sizeof(line1), "Dict: %s | Active ID=%d | Ignored wrong IDs: %d",
                          m_cfg.dictionaryName.c_str(), res.validTagId, res.rejectedWrongIdCount);
        } else {
            std::snprintf(line1, sizeof(line1), "Dict: %s | Valid ID=%d | Ignored wrong IDs: %d",
                          m_cfg.dictionaryName.c_str(), m_cfg.validTagId, res.rejectedWrongIdCount);
        }
        if (res.detected && res.targetFrd.valid) {
            const double yawErrDeg = res.hasTagYaw ? (res.tagYawErrRad * 180.0 / CV_PI) : 0.0;
            std::snprintf(line2, sizeof(line2), "PAD CAM (m): X=%.2f  Y=%.2f  Z=%.2f  |  YawErr=%+.1f deg",
                          res.poseCam.xCamM, res.poseCam.yCamM, res.poseCam.zCamM, yawErrDeg);
            std::snprintf(line3, sizeof(line3), "BODY_FRD (m): Fwd=%.2f  Right=%.2f  Down=%.2f  Dist=%.2f",
                          res.targetFrd.xFwdM, res.targetFrd.yRightM, res.targetFrd.zDownM, res.targetFrd.distanceM);
            cv::putText(res.debugImage, line1, cv::Point(20, 32), cv::FONT_HERSHEY_SIMPLEX, 0.49, cv::Scalar(220, 220, 220), 1);
            cv::putText(res.debugImage, line2, cv::Point(20, 56), cv::FONT_HERSHEY_SIMPLEX, 0.49, cv::Scalar(180, 255, 180), 1);
            cv::putText(res.debugImage, line3, cv::Point(20, 80), cv::FONT_HERSHEY_SIMPLEX, 0.49, cv::Scalar(0, 255, 0), 1);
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
