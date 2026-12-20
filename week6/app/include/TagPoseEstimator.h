#pragma once

#include "FrameTransformer.h"
#include "Types.h"

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <string>

namespace precland {

struct VisionConfig {
    int imageWidth = 800;
    int imageHeight = 600;
    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;

    std::string dictionaryName = "DICT_APRILTAG_36h11";
    int validTagId = 0;
    float tagSizeM = 0.40f;

    float camOffsetXFrdM = 0.0f;
    float camOffsetYFrdM = 0.0f;
    float camOffsetZFrdM = 0.05f;

    std::string gzCameraTopic = "/downward_camera/image";
};

struct TagDetectionResult {
    bool detected = false;           // true nếu tìm thấy đúng valid_tag_id và solvePnP thành công
    int validTagId = -1;
    int rejectedWrongIdCount = 0;    // Số lượng tag sai ID bị bỏ qua trong frame này
    int totalMarkersSeen = 0;        // Tổng số marker nhận diện được trong frame

    cv::Vec3d rvec{};
    cv::Vec3d tvec{};                // (x_c, y_c, z_c) [m] trong hệ Camera Optical
    PoseCam poseCam{};
    TargetBodyFRD targetFrd{};
    cv::Mat debugImage;              // Ảnh vẽ khung xanh/đỏ, trục 3D và HUD tọa độ BODY_FRD
};

class TagPoseEstimator {
public:
    TagPoseEstimator() = default;

    bool loadConfig(const std::string &yamlPath, std::string *errOut = nullptr);
    bool configure(const VisionConfig &cfg, std::string *errOut = nullptr);

    const VisionConfig &config() const { return m_cfg; }

    TagDetectionResult estimate(
        const cv::Mat &bgrFrame,
        uint64_t timestampUsec = 0,
        bool drawOverlay = true) const;

    static bool resolveDictionary(const std::string &name, cv::aruco::PREDEFINED_DICTIONARY_NAME &outId);

private:
    VisionConfig m_cfg;
    cv::Ptr<cv::aruco::Dictionary> m_dictionary;
    cv::Ptr<cv::aruco::DetectorParameters> m_detectorParams;
    bool m_ready = false;
};

} // namespace precland
