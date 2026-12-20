#pragma once

#include "Types.h"

namespace precland {

// Tọa độ tâm Tag 3D trong hệ quang học Camera (OpenCV Optical Frame):
// +X_c: sang PHẢI của khung ảnh (Right)
// +Y_c: xuống DƯỚI của khung ảnh (Down in image => REAR / phía SAU mũi Drone)
// +Z_c: hướng dọc trục quang học đi ra khỏi ống kính (thẳng xuống mặt đất)
struct PoseCam {
    bool valid = false;
    float xCamM = 0.0f;
    float yCamM = 0.0f;
    float zCamM = 0.0f;
    uint64_t timestampUsec = 0;
};

// =============================================================================
// Module FrameTransformer (Tuần 6):
// Chuyển đổi vị trí 3D từ hệ trục Camera Optical (OpenCV) sang hệ thân Drone
// MAV_FRAME_BODY_FRD (12): +X Forward, +Y Right, +Z Down.
// Áp dụng cho camera gắn cố định hướng thẳng xuống đáy (pitch = +90° trong FLU,
// cạnh trên của khung ảnh hướng về phía mũi Drone).
// =============================================================================
class FrameTransformer {
public:
    static TargetBodyFRD cameraToBodyFRD(
        const PoseCam &cam,
        float camOffsetXFrdM = 0.0f,
        float camOffsetYFrdM = 0.0f,
        float camOffsetZFrdM = 0.05f);
};

} // namespace precland
