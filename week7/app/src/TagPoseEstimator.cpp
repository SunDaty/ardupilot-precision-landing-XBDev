#include "TagPoseEstimator.h"
#include "CalibrationMetrics.h"
#include "YamlCalibrationLoader.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <vector>

namespace precland {

namespace {
std::string toLowerCopy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return s;
}

bool isFiniteVec3(const cv::Vec3d &v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool allFiniteDouble(const cv::Mat &mat) {
    for (int r = 0; r < mat.rows; ++r) {
        for (int c = 0; c < mat.cols; ++c) {
            if (!std::isfinite(mat.at<double>(r, c))) {
                return false;
            }
        }
    }
    return true;
}

cv::Point2f mapTextPoint(const cv::Point2f &pt, int imgWidth, bool mirrorPreview) {
    if (!mirrorPreview) {
        return pt;
    }
    return cv::Point2f(static_cast<float>(imgWidth - 1) - pt.x, pt.y);
}

void drawSemiTransparentBox(cv::Mat &img, const cv::Rect &rect, double alpha = 0.65) {
    const cv::Rect clamped = rect & cv::Rect(0, 0, img.cols, img.rows);
    if (clamped.width <= 0 || clamped.height <= 0) {
        return;
    }
    cv::Mat roi = img(clamped);
    cv::Mat dark(roi.size(), roi.type(), cv::Scalar(16, 16, 16));
    cv::addWeighted(dark, alpha, roi, 1.0 - alpha, 0.0, roi);
}
} // namespace

bool TagPoseEstimator::resolveDictionary(
    const std::string &name,
    cv::aruco::PREDEFINED_DICTIONARY_NAME &outId,
    std::string *canonicalNameOut) {
    const std::string low = toLowerCopy(name);
    if (low == "dict_6x6_50" || low == "aruco_6x6_50") {
        outId = cv::aruco::DICT_6X6_50;
        if (canonicalNameOut) *canonicalNameOut = "DICT_6X6_50";
        return true;
    }
    if (low == "dict_4x4_50" || low == "aruco_4x4_50") {
        outId = cv::aruco::DICT_4X4_50;
        if (canonicalNameOut) *canonicalNameOut = "DICT_4X4_50";
        return true;
    }
    if (low == "dict_apriltag_36h11" || low == "apriltag_36h11") {
        outId = cv::aruco::DICT_APRILTAG_36h11;
        if (canonicalNameOut) *canonicalNameOut = "DICT_APRILTAG_36h11";
        return true;
    }
    if (low == "dict_apriltag_36h10" || low == "apriltag_36h10") {
        outId = cv::aruco::DICT_APRILTAG_36h10;
        if (canonicalNameOut) *canonicalNameOut = "DICT_APRILTAG_36h10";
        return true;
    }
    if (low == "dict_5x5_50" || low == "aruco_5x5_50") {
        outId = cv::aruco::DICT_5X5_50;
        if (canonicalNameOut) *canonicalNameOut = "DICT_5X5_50";
        return true;
    }
    if (low == "dict_6x6_250" || low == "aruco_6x6_250") {
        outId = cv::aruco::DICT_6X6_250;
        if (canonicalNameOut) *canonicalNameOut = "DICT_6X6_250";
        return true;
    }
    return false;
}

bool TagPoseEstimator::resolveCornerRefinement(
    const std::string &name,
    const std::string &canonicalDictName,
    cv::aruco::CornerRefineMethod &outMethod,
    std::string *canonicalNameOut) {
    const std::string low = toLowerCopy(name);
    if (low.empty() || low == "auto") {
        if (canonicalDictName.rfind("DICT_APRILTAG_", 0) == 0) {
            outMethod = cv::aruco::CORNER_REFINE_APRILTAG;
            if (canonicalNameOut) *canonicalNameOut = "CORNER_REFINE_APRILTAG";
        } else {
            outMethod = cv::aruco::CORNER_REFINE_SUBPIX;
            if (canonicalNameOut) *canonicalNameOut = "CORNER_REFINE_SUBPIX";
        }
        return true;
    }
    if (low == "none" || low == "corner_refine_none") {
        outMethod = cv::aruco::CORNER_REFINE_NONE;
        if (canonicalNameOut) *canonicalNameOut = "CORNER_REFINE_NONE";
        return true;
    }
    if (low == "subpix" || low == "corner_refine_subpix") {
        outMethod = cv::aruco::CORNER_REFINE_SUBPIX;
        if (canonicalNameOut) *canonicalNameOut = "CORNER_REFINE_SUBPIX";
        return true;
    }
    if (low == "contour" || low == "corner_refine_contour") {
        outMethod = cv::aruco::CORNER_REFINE_CONTOUR;
        if (canonicalNameOut) *canonicalNameOut = "CORNER_REFINE_CONTOUR";
        return true;
    }
    if (low == "apriltag" || low == "corner_refine_apriltag") {
        outMethod = cv::aruco::CORNER_REFINE_APRILTAG;
        if (canonicalNameOut) *canonicalNameOut = "CORNER_REFINE_APRILTAG";
        return true;
    }
    return false;
}

bool TagPoseEstimator::loadConfig(const std::string &yamlPath, std::string *errOut) {
    CameraCalibration calib;
    if (!YamlCalibrationLoader::load(yamlPath, calib, errOut)) {
        return false;
    }

    cv::FileStorage fs(yamlPath, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        if (errOut) {
            *errOut = "Không thể mở file cấu hình YAML: " + yamlPath;
        }
        return false;
    }

    VisionConfig cfg;
    cfg.imageWidth = calib.imageWidth;
    cfg.imageHeight = calib.imageHeight;
    cfg.cameraMatrix = calib.cameraMatrix;
    cfg.distCoeffs = calib.distCoeffs;
    cfg.reprojectionError = calib.reprojectionError;

    if (!fs["dictionary"].empty()) fs["dictionary"] >> cfg.dictionaryName;
    if (!fs["corner_refinement"].empty()) fs["corner_refinement"] >> cfg.cornerRefinement;
    if (!fs["mount"].empty()) {
        std::string mountStr;
        fs["mount"] >> mountStr;
        if (!FrameTransformer::parseMount(mountStr, cfg.mount)) {
            if (errOut) {
                *errOut = "Giá trị mount không hợp lệ trong YAML: " + mountStr + " (chỉ hỗ trợ downward | front_webcam)";
            }
            return false;
        }
    }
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

    cv::Mat k64;
    cfg.cameraMatrix.convertTo(k64, CV_64F);
    if (!allFiniteDouble(k64) || k64.at<double>(0, 0) <= 0.0 || k64.at<double>(1, 1) <= 0.0) {
        if (errOut) {
            *errOut = "Ma trận camera_matrix (K) chứa giá trị không hợp lệ.";
        }
        return false;
    }

    cv::Mat d64;
    if (cfg.distCoeffs.empty()) {
        d64 = cv::Mat::zeros(1, 5, CV_64F);
    } else {
        cv::Mat tmp;
        cfg.distCoeffs.convertTo(tmp, CV_64F);
        if (!tmp.isContinuous()) {
            tmp = tmp.clone();
        }
        d64 = tmp.reshape(1, 1).clone();
        if (!allFiniteDouble(d64)) {
            if (errOut) {
                *errOut = "dist_coeffs (D) chứa giá trị NaN/Inf.";
            }
            return false;
        }
    }

    std::vector<ValidTagSpec> tags = cfg.validTags;
    if (tags.empty()) {
        tags.push_back(ValidTagSpec{cfg.validTagId, cfg.tagSizeM, 0.0f, 0.0f});
    }
    for (const auto &spec : tags) {
        if (spec.sizeM <= 0.0f || !std::isfinite(spec.sizeM)) {
            if (errOut) {
                *errOut = "size_m / tag_size_m phải hữu hạn và lớn hơn 0.";
            }
            return false;
        }
    }

    cv::aruco::PREDEFINED_DICTIONARY_NAME dictId{};
    std::string canonicalDict;
    if (!resolveDictionary(cfg.dictionaryName, dictId, &canonicalDict)) {
        if (errOut) {
            *errOut = "Từ điển marker không được hỗ trợ: " + cfg.dictionaryName +
                      " (hỗ trợ: aruco_6x6_50, aruco_4x4_50, apriltag_36h11)";
        }
        return false;
    }

    cv::aruco::CornerRefineMethod refineMethod = cv::aruco::CORNER_REFINE_APRILTAG;
    std::string canonicalRefine;
    if (!resolveCornerRefinement(cfg.cornerRefinement, canonicalDict, refineMethod, &canonicalRefine)) {
        if (errOut) {
            *errOut = "Chế độ corner refinement không hợp lệ: " + cfg.cornerRefinement +
                      " (hỗ trợ: auto, none, subpix, contour, apriltag)";
        }
        return false;
    }

    m_cfg = cfg;
    m_cfg.dictionaryName = canonicalDict;
    m_cfg.validTags = std::move(tags);
    m_cfg.validTagId = m_cfg.validTags.front().id;
    m_cfg.tagSizeM = m_cfg.validTags.front().sizeM;
    m_cfg.cameraMatrix = k64;
    m_cfg.distCoeffs = d64;
    m_activeRefineName = canonicalRefine;

    // BẮT BUỘC dùng API OpenCV 4.5.4 (KHÔNG dùng cv::aruco::ArucoDetector của 4.7+)
    m_dictionary = cv::aruco::getPredefinedDictionary(dictId);
    m_detectorParams = cv::aruco::DetectorParameters::create();
    m_detectorParams->cornerRefinementMethod = refineMethod;
    m_detectorParams->minMarkerPerimeterRate = 0.015;
    m_ready = true;
    return true;
}

TagDetectionResult TagPoseEstimator::estimate(
    const cv::Mat &bgrFrame,
    uint64_t timestampUsec,
    bool drawOverlay,
    bool mirrorPreview) const {
    TagDetectionResult res;
    if (!m_ready || bgrFrame.empty()) {
        return res;
    }

    if (drawOverlay) {
        res.debugImage = bgrFrame.clone();
    }

    // KHÔNG BAO GIỜ gọi cv::flip() trên ảnh đầu vào detectMarkers / solvePnP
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

    struct TextLabel {
        std::string text;
        cv::Point2f anchor;
        double scale;
        cv::Scalar color;
        int thickness;
    };
    std::vector<TextLabel> labels;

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
                labels.push_back(TextLabel{
                    "IGNORED ID=" + std::to_string(id),
                    c[0] + cv::Point2f(0.0f, -8.0f),
                    0.55,
                    cv::Scalar(0, 0, 255),
                    2});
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

        if (drawOverlay) {
            for (size_t i = 0; i < ids.size(); ++i) {
                if (static_cast<int>(i) == bestMarkerIdx) continue;
                if (findPriority(ids[i]) >= 0) {
                    const auto &sc = corners[i];
                    for (int k = 0; k < 4; ++k) {
                        cv::line(res.debugImage, sc[k], sc[(k + 1) % 4], cv::Scalar(255, 220, 0), 2);
                    }
                    labels.push_back(TextLabel{
                        "STDBY ID=" + std::to_string(ids[i]),
                        sc[0] + cv::Point2f(0.0f, -8.0f),
                        0.50,
                        cv::Scalar(255, 220, 0),
                        1});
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

        const double minDepthM = (m_cfg.mount == CameraMount::Downward) ? 0.05 : 0.0;
        if (ok && isFiniteVec3(rvec) && isFiniteVec3(tvec) && tvec[2] > minDepthM) {
            const bool hasOffset = (std::fabs(spec.bullseyeOffsetEastM) > 1e-6f) ||
                                   (std::fabs(spec.bullseyeOffsetNorthM) > 1e-6f);
            cv::Vec3d bullseyeCam = tvec;
            if (hasOffset) {
                cv::Mat R;
                cv::Rodrigues(rvec, R);
                const cv::Vec3d offsetTag(spec.bullseyeOffsetEastM, spec.bullseyeOffsetNorthM, 0.0);
                const cv::Mat pCam = R * cv::Mat(offsetTag) + cv::Mat(tvec);
                bullseyeCam = cv::Vec3d(
                    pCam.at<double>(0),
                    pCam.at<double>(1),
                    pCam.at<double>(2));
            }

            if (isFiniteVec3(bullseyeCam) && bullseyeCam[2] > minDepthM) {
                PoseCam poseCam;
                poseCam.valid = true;
                poseCam.xCamM = static_cast<float>(bullseyeCam[0]);
                poseCam.yCamM = static_cast<float>(bullseyeCam[1]);
                poseCam.zCamM = static_cast<float>(bullseyeCam[2]);
                poseCam.timestampUsec = timestampUsec;

                const TargetBodyFRD frd = FrameTransformer::cameraToBodyFRD(
                    poseCam,
                    m_cfg.camOffsetXFrdM,
                    m_cfg.camOffsetYFrdM,
                    m_cfg.camOffsetZFrdM,
                    m_cfg.mount);

                if (frd.valid) {
                    res.detected = true;
                    res.validTagId = spec.id;
                    res.rvec = rvec;
                    res.tvec = bullseyeCam;
                    res.poseCam = poseCam;
                    res.targetFrd = frd;
                    res.reprojErrorPx = CalibrationMetrics::computeFrameReprojError(
                        objPts, c, rvec, tvec, m_cfg.cameraMatrix, m_cfg.distCoeffs,
                        &res.maxCornerErrorPx);
                    res.orientationFrd = CalibrationMetrics::markerRvecToBodyFRDEuler(rvec);
                    if (res.orientationFrd.valid) {
                        res.targetFrd.hasOrientation = true;
                        res.targetFrd.rollDeg = static_cast<float>(res.orientationFrd.rollDeg);
                        res.targetFrd.pitchDeg = static_cast<float>(res.orientationFrd.pitchDeg);
                        res.targetFrd.yawDeg = static_cast<float>(res.orientationFrd.yawDeg);
                    }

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
                            labels.push_back(TextLabel{
                                "PAD(0,0)",
                                padPx + cv::Point2f(8.0f, 4.0f),
                                0.48,
                                cv::Scalar(255, 0, 255),
                                2});
                        }
                        labels.push_back(TextLabel{
                            tagLbl,
                            c[0] + cv::Point2f(0.0f, -10.0f),
                            0.60,
                            cv::Scalar(0, 255, 0),
                            2});
                    }
                }
            }
        }
    }

    if (drawOverlay) {
        // Chỉ lật bản sao debugImage sau khi đã detectMarkers + solvePnP + vẽ trục 3D
        if (mirrorPreview) {
            cv::flip(res.debugImage, res.debugImage, 1);
        }

        // Vẽ chữ label SAU khi flip để chữ không bị ngược
        for (const auto &lbl : labels) {
            cv::putText(res.debugImage,
                        lbl.text,
                        mapTextPoint(lbl.anchor, res.debugImage.cols, mirrorPreview),
                        cv::FONT_HERSHEY_SIMPLEX,
                        lbl.scale,
                        lbl.color,
                        lbl.thickness);
        }

        // Vẽ tâm khung ảnh (chữ thập màu vàng) làm mốc tham chiếu
        const int cx = res.debugImage.cols / 2;
        const int cy = res.debugImage.rows / 2;
        cv::line(res.debugImage, cv::Point(cx - 12, cy), cv::Point(cx + 12, cy), cv::Scalar(0, 255, 255), 1);
        cv::line(res.debugImage, cv::Point(cx, cy - 12), cv::Point(cx, cy + 12), cv::Scalar(0, 255, 255), 1);

        // Nền HUD góc trên trái (bán trong suốt, 5 dòng gọn cho 640x480)
        const int hudW = std::min(624, std::max(220, res.debugImage.cols - 16));
        drawSemiTransparentBox(res.debugImage, cv::Rect(8, 8, hudW, 110), 0.68);
        char line1[192];
        char line2[192];
        char line3[192];
        char line4[192];
        char line5[192];
        const int displayId = res.detected ? res.validTagId : m_cfg.validTagId;
        std::snprintf(line1, sizeof(line1),
                      "%s | %s | ID=%d | Wrong=%d%s",
                      m_cfg.dictionaryName.c_str(),
                      FrameTransformer::mountName(m_cfg.mount).c_str(),
                      displayId,
                      res.rejectedWrongIdCount,
                      mirrorPreview ? " [MIRROR]" : "");
        if (m_cfg.reprojectionError >= 0.0) {
            std::snprintf(line5, sizeof(line5),
                          "Calib RMS: %.3f px [%s] | Refine: %s",
                          m_cfg.reprojectionError,
                          m_cfg.reprojectionError < 0.5 ? "OK" : "WARN>=0.5",
                          m_activeRefineName.c_str());
        } else {
            std::snprintf(line5, sizeof(line5),
                          "Calib RMS: N/A | Refine: %s",
                          m_activeRefineName.c_str());
        }
        const cv::Scalar line5Color = (m_cfg.reprojectionError >= 0.5)
                                          ? cv::Scalar(0, 120, 255)
                                          : cv::Scalar(200, 220, 200);

        if (res.detected && res.targetFrd.valid) {
            if (res.reprojErrorPx >= 0.0) {
                std::snprintf(line2, sizeof(line2),
                              "tvec(m): %+.3f %+.3f %.3f | PnP Reproj: %.2f px (max %.2f)",
                              res.poseCam.xCamM, res.poseCam.yCamM, res.poseCam.zCamM,
                              res.reprojErrorPx, res.maxCornerErrorPx);
            } else {
                std::snprintf(line2, sizeof(line2),
                              "tvec(m): %+.3f %+.3f %.3f | PnP Reproj: N/A",
                              res.poseCam.xCamM, res.poseCam.yCamM, res.poseCam.zCamM);
            }
            const cv::Scalar reprojColor = (res.reprojErrorPx < 0.0)
                                               ? cv::Scalar(180, 255, 180)
                                               : (res.reprojErrorPx < 1.0
                                                      ? cv::Scalar(0, 255, 0)
                                                      : (res.reprojErrorPx <= 2.5
                                                             ? cv::Scalar(0, 220, 255)
                                                             : cv::Scalar(0, 100, 255)));
            std::snprintf(line3, sizeof(line3),
                          "BODY_FRD(m): Fwd=%+.3f  Right=%+.3f  Down=%.3f  Dist=%.3f",
                          res.targetFrd.xFwdM, res.targetFrd.yRightM, res.targetFrd.zDownM, res.targetFrd.distanceM);
            if (res.orientationFrd.valid) {
                std::snprintf(line4, sizeof(line4),
                              "RPY(deg): Roll=%+.1f  Pitch=%+.1f  Yaw=%+.1f",
                              res.orientationFrd.rollDeg,
                              res.orientationFrd.pitchDeg,
                              res.orientationFrd.yawDeg);
            } else {
                std::snprintf(line4, sizeof(line4), "RPY(deg): N/A");
            }
            cv::putText(res.debugImage, line1, cv::Point(14, 26), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(220, 220, 220), 1);
            cv::putText(res.debugImage, line2, cv::Point(14, 47), cv::FONT_HERSHEY_SIMPLEX, 0.41, reprojColor, 1);
            cv::putText(res.debugImage, line3, cv::Point(14, 68), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(0, 255, 0), 1);
            cv::putText(res.debugImage, line4, cv::Point(14, 89), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(255, 230, 120), 1);
            cv::putText(res.debugImage, line5, cv::Point(14, 109), cv::FONT_HERSHEY_SIMPLEX, 0.40, line5Color, 1);
        } else {
            std::snprintf(line2, sizeof(line2), "STATUS: NO VALID TAG (POSE=NONE)");
            std::snprintf(line3, sizeof(line3), "Total markers seen: %d", res.totalMarkersSeen);
            cv::putText(res.debugImage, line1, cv::Point(14, 26), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(220, 220, 220), 1);
            cv::putText(res.debugImage, line2, cv::Point(14, 47), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(0, 120, 255), 1);
            cv::putText(res.debugImage, line3, cv::Point(14, 68), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(180, 180, 180), 1);
            cv::putText(res.debugImage, line5, cv::Point(14, 109), cv::FONT_HERSHEY_SIMPLEX, 0.40, line5Color, 1);
        }
    }

    return res;
}

} // namespace precland
