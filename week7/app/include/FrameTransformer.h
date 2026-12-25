#pragma once

#include "CalibrationMetrics.h"
#include "Types.h"

#include <opencv2/core.hpp>
#include <string>

namespace precland {

// Tọa độ tâm Tag 3D trong hệ quang học Camera (OpenCV Optical Frame):
// +X_c: sang PHẢI của khung ảnh (Right)
// +Y_c: xuống DƯỚI của khung ảnh (Down in image)
// +Z_c: hướng dọc trục quang học đi ra khỏi ống kính
struct PoseCam {
    bool valid = false;
    float xCamM = 0.0f;
    float yCamM = 0.0f;
    float zCamM = 0.0f;
    uint64_t timestampUsec = 0;
};

// =============================================================================
// Module FrameTransformer:
// Chuyển đổi vị trí 3D từ hệ trục Camera Optical (OpenCV) sang hệ thân Drone
// MAV_FRAME_BODY_FRD (12): +X Forward, +Y Right, +Z Down.
// Hỗ trợ 2 kiểu lắp đặt:
//  - Downward: camera hướng thẳng xuống đáy (kế thừa week6, cộng offset).
//  - FrontWebcam: webcam laptop đứng đối diện người test
//      x_fwd   = -tvec.y
//      y_right = +tvec.x
//      z_down  = +tvec.z
//      dist    = norm(tvec)
// =============================================================================
class FrameTransformer {
public:
    static bool parseMount(const std::string &name, CameraMount &outMount);
    static std::string mountName(CameraMount mount);

    static TargetBodyFRD cameraToBodyFRD(
        const PoseCam &cam,
        float camOffsetXFrdM = 0.0f,
        float camOffsetYFrdM = 0.0f,
        float camOffsetZFrdM = 0.05f,
        CameraMount mount = CameraMount::Downward);

    // Quy đổi vector quay rvec của marker (SOLVEPNP_IPPE_SQUARE) sang Roll/Pitch/Yaw hệ BODY_FRD
    static EulerAngles markerRvecToBodyFRDEuler(const cv::Vec3d &rvec);
};

} // namespace precland
