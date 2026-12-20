#pragma once

#include "Types.h"

namespace precland {

// =============================================================================
// Module SyntheticTargetGen (Tuần 5):
// Sinh tọa độ mục tiêu bàn đáp 3D tổng hợp trong hệ trục thân Drone (BODY_FRD)
// từ vị trí hiện tại của Drone (LOCAL_NED), góc nghiêng (roll, pitch, yaw) và
// tọa độ bàn đáp cố định trên mặt đất (LOCAL_NED).
// =============================================================================
class SyntheticTargetGen {
public:
    static TargetBodyFRD computeBodyFRD(
        float droneNorthM,
        float droneEastM,
        float droneDownM,
        float rollRad,
        float pitchRad,
        float yawRad,
        float padNorthM,
        float padEastM,
        float padDownM = 0.0f,
        uint64_t timestampUsec = 0);
};

} // namespace precland
