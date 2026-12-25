#include "FrameTransformer.h"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace precland {

namespace {
std::string toLowerCopy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return s;
}
} // namespace

bool FrameTransformer::parseMount(const std::string &name, CameraMount &outMount) {
    const std::string low = toLowerCopy(name);
    if (low == "downward") {
        outMount = CameraMount::Downward;
        return true;
    }
    if (low == "front_webcam") {
        outMount = CameraMount::FrontWebcam;
        return true;
    }
    return false;
}

std::string FrameTransformer::mountName(CameraMount mount) {
    return (mount == CameraMount::FrontWebcam) ? "front_webcam" : "downward";
}

TargetBodyFRD FrameTransformer::cameraToBodyFRD(
    const PoseCam &cam,
    float camOffsetXFrdM,
    float camOffsetYFrdM,
    float camOffsetZFrdM,
    CameraMount mount) {
    TargetBodyFRD out;
    out.timestampUsec = cam.timestampUsec;

    // Phòng thủ chặt: loại bỏ cờ invalid, NaN/Inf hoặc tvec.z <= 0
    if (!cam.valid ||
        !std::isfinite(cam.xCamM) ||
        !std::isfinite(cam.yCamM) ||
        !std::isfinite(cam.zCamM) ||
        cam.zCamM <= 0.0f) {
        out.valid = false;
        return out;
    }

    if (mount == CameraMount::FrontWebcam) {
        // Webcam laptop đứng đối diện người test:
        //  x_fwd = -tvec.y, y_right = +tvec.x, z_down = +tvec.z, distance = norm(tvec)
        out.xFwdM   = -cam.yCamM;
        out.yRightM =  cam.xCamM;
        out.zDownM  =  cam.zCamM;
        out.distanceM = std::sqrt(cam.xCamM * cam.xCamM +
                                  cam.yCamM * cam.yCamM +
                                  cam.zCamM * cam.zCamM);
        out.valid = std::isfinite(out.xFwdM) &&
                    std::isfinite(out.yRightM) &&
                    std::isfinite(out.zDownM) &&
                    std::isfinite(out.distanceM) &&
                    (out.zDownM > 0.0f) &&
                    (out.distanceM > 0.0f);
    } else {
        // Downward (kế thừa chính xác Tuần 6):
        //  - Tag ở nửa trên ảnh (y_c < 0) => phía TRƯỚC mũi Drone => X_FRD = -y_c > 0
        //  - Tag ở nửa phải ảnh (x_c > 0) => bên CÁNH PHẢI Drone  => Y_FRD = +x_c > 0
        //  - Tag cách ống kính z_c > 0    => dưới đáy Drone       => Z_FRD = +z_c + offset_z
        out.xFwdM   = -cam.yCamM + camOffsetXFrdM;
        out.yRightM =  cam.xCamM + camOffsetYFrdM;
        out.zDownM  =  cam.zCamM + camOffsetZFrdM;
        out.distanceM = std::sqrt(out.xFwdM * out.xFwdM +
                                  out.yRightM * out.yRightM +
                                  out.zDownM * out.zDownM);
        // distanceM bắt buộc > 0 để ArduPilot AC_PrecLand_MAVLink chấp nhận bản tin
        out.valid = std::isfinite(out.xFwdM) &&
                    std::isfinite(out.yRightM) &&
                    std::isfinite(out.zDownM) &&
                    std::isfinite(out.distanceM) &&
                    (out.zDownM > 0.05f) &&
                    (out.distanceM > 0.05f);
    }

    if (!out.valid) {
        out.xFwdM = 0.0f;
        out.yRightM = 0.0f;
        out.zDownM = 0.0f;
        out.distanceM = 0.0f;
    }
    return out;
}

EulerAngles FrameTransformer::markerRvecToBodyFRDEuler(const cv::Vec3d &rvec) {
    return CalibrationMetrics::markerRvecToBodyFRDEuler(rvec);
}

} // namespace precland
