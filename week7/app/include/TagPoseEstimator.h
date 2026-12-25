#pragma once

#include "CalibrationMetrics.h"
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
    double reprojectionError = -1.0;

    std::string dictionaryName = "DICT_APRILTAG_36h11";
    std::string cornerRefinement = "auto"; // auto | none | subpix | contour | apriltag
    CameraMount mount = CameraMount::Downward;

    int validTagId = 0;
    float tagSizeM = 0.40f;
    // Danh sách tag hợp lệ theo thứ tự ưu tiên (phần tử đầu tiên ưu tiên cao nhất)
    std::vector<ValidTagSpec> validTags;

    float camOffsetXFrdM = 0.0f;
    float camOffsetYFrdM = 0.0f;
    float camOffsetZFrdM = 0.05f;

    std::string gzCameraTopic = "/downward_camera/image";
};

struct TagDetectionResult {
    bool detected = false;           // true nếu tìm thấy tag hợp lệ và solvePnP hợp lệ
    int validTagId = -1;
    int rejectedWrongIdCount = 0;    // Số lượng tag sai ID bị bỏ qua trong frame này
    int totalMarkersSeen = 0;        // Tổng số marker nhận diện được trong frame

    cv::Vec3d rvec{};
    cv::Vec3d tvec{};                // Tọa độ tâm mục tiêu [m] trong hệ Camera Optical
    PoseCam poseCam{};
    TargetBodyFRD targetFrd{};
    EulerAngles orientationFrd{};    // Góc xoay Roll/Pitch/Yaw trong hệ BODY_FRD (rad & deg)
    double reprojErrorPx = -1.0;     // Sai số tái chiếu RMSE 4 góc marker (px)
    double maxCornerErrorPx = -1.0;  // Sai số góc đơn lớn nhất (px)
    cv::Mat debugImage;              // Ảnh vẽ khung xanh/đỏ, trục 3D và HUD tọa độ BODY_FRD
};

class TagPoseEstimator {
public:
    TagPoseEstimator() = default;

    bool loadConfig(const std::string &yamlPath, std::string *errOut = nullptr);
    bool configure(const VisionConfig &cfg, std::string *errOut = nullptr);

    const VisionConfig &config() const { return m_cfg; }
    const std::string &activeRefinementName() const { return m_activeRefineName; }

    // LƯU Ý: KHÔNG bao giờ lật ảnh trước detectMarkers/solvePnP.
    // mirrorPreview chỉ lật bản sao debugImage dùng cho cv::imshow.
    TagDetectionResult estimate(
        const cv::Mat &bgrFrame,
        uint64_t timestampUsec = 0,
        bool drawOverlay = true,
        bool mirrorPreview = false) const;

    static bool resolveDictionary(
        const std::string &name,
        cv::aruco::PREDEFINED_DICTIONARY_NAME &outId,
        std::string *canonicalNameOut = nullptr);

    static bool resolveCornerRefinement(
        const std::string &name,
        const std::string &canonicalDictName,
        cv::aruco::CornerRefineMethod &outMethod,
        std::string *canonicalNameOut = nullptr);

private:
    VisionConfig m_cfg;
    std::string m_activeRefineName = "CORNER_REFINE_APRILTAG";
    cv::Ptr<cv::aruco::Dictionary> m_dictionary;
    cv::Ptr<cv::aruco::DetectorParameters> m_detectorParams;
    bool m_ready = false;
};

} // namespace precland
