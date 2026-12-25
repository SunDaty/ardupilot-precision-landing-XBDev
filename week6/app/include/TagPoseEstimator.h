#pragma once

#include "FrameTransformer.h"
#include "Types.h"

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace precland {

struct ValidTagSpec {
    int id = 0;
    float sizeM = 0.40f;
    // Tọa độ tâm bãi đáp (0, 0) tính từ tâm tag này trong hệ trục Tag (+X_tag = East, +Y_tag = North)
    float bullseyeOffsetEastM = 0.0f;
    float bullseyeOffsetNorthM = 0.0f;
};

struct VisionConfig {
    int imageWidth = 800;
    int imageHeight = 600;
    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;

    std::string dictionaryName = "DICT_APRILTAG_36h11";
    int validTagId = 0;
    float tagSizeM = 0.40f;
    // Danh sách tag hợp lệ theo thứ tự ưu tiên (phần tử đầu tiên ưu tiên cao nhất, ví dụ ID=0 trước ID=1)
    std::vector<ValidTagSpec> validTags;

    float camOffsetXFrdM = 0.0f;
    float camOffsetYFrdM = 0.0f;
    float camOffsetZFrdM = 0.05f;

    std::string gzCameraTopic = "/downward_camera/image";
};

struct TagDetectionResult {
    bool detected = false;           // true nếu tìm thấy tag hợp lệ và solvePnP thành công
    int validTagId = -1;
    int rejectedWrongIdCount = 0;    // Số lượng tag sai ID bị bỏ qua trong frame này
    int totalMarkersSeen = 0;        // Tổng số marker nhận diện được trong frame

    cv::Vec3d rvec{};
    cv::Vec3d tvec{};                // Tọa độ tâm đáp (0,0) [m] trong hệ Camera Optical
    bool hasTagYaw = false;
    float tagYawErrRad = 0.0f;       // Sai lệch yaw cạnh trên tag (+Y_tag) so với mũi Drone (+X_FRD), rad (+CW / -CCW)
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
