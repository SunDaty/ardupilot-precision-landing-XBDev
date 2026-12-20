#include "FrameTransformer.h"

#include <cmath>

namespace precland {

TargetBodyFRD FrameTransformer::cameraToBodyFRD(
    const PoseCam &cam,
    float camOffsetXFrdM,
    float camOffsetYFrdM,
    float camOffsetZFrdM) {
    TargetBodyFRD out;
    out.timestampUsec = cam.timestampUsec;

    if (!cam.valid) {
        out.valid = false;
        return out;
    }

    // Phép đổi trục từ OpenCV Camera Optical Frame -> MAV_FRAME_BODY_FRD:
    //  - Tag ở nửa trên ảnh (y_c < 0) => nằm phía TRƯỚC mũi Drone => X_FRD = -y_c > 0
    //  - Tag ở nửa phải ảnh (x_c > 0) => nằm bên CÁNH PHẢI Drone  => Y_FRD = +x_c > 0
    //  - Tag cách ống kính z_c > 0    => nằm dưới đáy Drone       => Z_FRD = +z_c + offset_z
    out.xFwdM   = -cam.yCamM + camOffsetXFrdM;
    out.yRightM =  cam.xCamM + camOffsetYFrdM;
    out.zDownM  =  cam.zCamM + camOffsetZFrdM;

    out.distanceM = std::sqrt(out.xFwdM * out.xFwdM +
                              out.yRightM * out.yRightM +
                              out.zDownM * out.zDownM);

    // distanceM bắt buộc > 0 để ArduPilot AC_PrecLand_MAVLink chấp nhận bản tin
    out.valid = (out.zDownM > 0.05f) && (out.distanceM > 0.05f);
    return out;
}

} // namespace precland
