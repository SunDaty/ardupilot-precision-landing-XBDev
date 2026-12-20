#include "SyntheticTargetGen.h"

#include <cmath>

namespace precland {

TargetBodyFRD SyntheticTargetGen::computeBodyFRD(
    float droneNorthM,
    float droneEastM,
    float droneDownM,
    float rollRad,
    float pitchRad,
    float yawRad,
    float padNorthM,
    float padEastM,
    float padDownM,
    uint64_t timestampUsec) {
    TargetBodyFRD out;
    out.timestampUsec = timestampUsec;

    // 1. Vector từ Drone tới tâm Bàn đáp trong hệ tọa độ mặt đất LOCAL_NED (m)
    const float dN = padNorthM - droneNorthM;
    const float dE = padEastM - droneEastM;
    const float dD = padDownM - droneDownM; // Khi Drone ở trên không (droneDownM < 0), dD > 0 (hướng xuống)

    // 2. Ma trận quay chuẩn ZYX: R_bn = R_z(yaw) * R_y(pitch) * R_x(roll)
    //    (biến đổi vector từ hệ thân BODY_FRD sang hệ đất LOCAL_NED)
    const float cr = std::cos(rollRad);
    const float sr = std::sin(rollRad);
    const float cp = std::cos(pitchRad);
    const float sp = std::sin(pitchRad);
    const float cy = std::cos(yawRad);
    const float sy = std::sin(yawRad);

    const float r00 = cy * cp;
    const float r01 = cy * sp * sr - sy * cr;
    const float r02 = cy * sp * cr + sy * sr;

    const float r10 = sy * cp;
    const float r11 = sy * sp * sr + cy * cr;
    const float r12 = sy * sp * cr - cy * sr;

    const float r20 = -sp;
    const float r21 = cp * sr;
    const float r22 = cp * cr;

    // 3. Chiếu ngược từ LOCAL_NED sang BODY_FRD bằng ma trận chuyển vị R_bn^T:
    //    v_FRD = R_bn^T * d_NED
    out.xFwdM   = r00 * dN + r10 * dE + r20 * dD;
    out.yRightM = r01 * dN + r11 * dE + r21 * dD;
    out.zDownM  = r02 * dN + r12 * dE + r22 * dD;

    out.distanceM = std::sqrt(out.xFwdM * out.xFwdM +
                              out.yRightM * out.yRightM +
                              out.zDownM * out.zDownM);

    // Cảm biến hướng xuống đáy chỉ nhìn thấy bàn đáp khi zDownM > 0.05m và distance > 0
    out.valid = (out.zDownM > 0.05f) && (out.distanceM > 0.05f);
    return out;
}

} // namespace precland
