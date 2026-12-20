#include "SyntheticTargetGen.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

bool approx(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

void require(bool cond, const char *msg) {
    if (!cond) {
        std::cerr << "[UNIT TEST FAILED] " << msg << std::endl;
        std::exit(1);
    }
}

} // namespace

int main() {
    using precland::SyntheticTargetGen;
    using precland::TargetBodyFRD;

    constexpr float kPi = 3.14159265358979323846f;

    // 1. Drone hướng mũi về Bắc (yaw = 0), bay tại độ cao 8m (down = -8), ở (N=-2.5, E=0), Pad ở (0, 0, 0)
    //    => Pad nằm PHÍA TRƯỚC +2.5m (+X_FRD), Right = 0, Down = +8.0m
    {
        TargetBodyFRD t = SyntheticTargetGen::computeBodyFRD(-2.5f, 0.0f, -8.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        require(t.valid, "Case Forward (yaw=0) must be valid");
        require(approx(t.xFwdM, +2.5f), "Case Forward: xFwdM must be +2.5");
        require(approx(t.yRightM, 0.0f), "Case Forward: yRightM must be 0.0");
        require(approx(t.zDownM, +8.0f), "Case Forward: zDownM must be +8.0");
        require(approx(t.distanceM, std::sqrt(2.5f * 2.5f + 64.0f)), "Case Forward: distanceM mismatch");
    }

    // 2. Drone hướng Bắc (yaw = 0), ở (N=+2.5, E=0, D=-8) => Pad ở PHÍA SAU -2.5m (-X_FRD)
    {
        TargetBodyFRD t = SyntheticTargetGen::computeBodyFRD(+2.5f, 0.0f, -8.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        require(t.valid && approx(t.xFwdM, -2.5f) && approx(t.yRightM, 0.0f), "Case Backward mismatch");
    }

    // 3. Drone hướng Bắc (yaw = 0), ở (N=0, E=-2.5, D=-8) => Pad ở BÊN PHẢI +2.5m (+Y_FRD)
    {
        TargetBodyFRD t = SyntheticTargetGen::computeBodyFRD(0.0f, -2.5f, -8.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        require(t.valid && approx(t.xFwdM, 0.0f) && approx(t.yRightM, +2.5f), "Case Right mismatch");
    }

    // 4. Drone hướng Bắc (yaw = 0), ở (N=0, E=+2.5, D=-8) => Pad ở BÊN TRÁI -2.5m (-Y_FRD)
    {
        TargetBodyFRD t = SyntheticTargetGen::computeBodyFRD(0.0f, +2.5f, -8.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        require(t.valid && approx(t.xFwdM, 0.0f) && approx(t.yRightM, -2.5f), "Case Left mismatch");
    }

    // 5. Kiểm chứng xoay góc Yaw = +90 độ (Drone quay mặt về hướng Đông):
    //    Drone ở (N=-2.0, E=0, D=-10), Pad ở (0, 0, 0) => Vector đất là (+2m Bắc, 0 Đông).
    //    Vì mặt Drone hướng Đông, hướng Bắc chính là BÊN CÁNH TRÁI (-Y_FRD = -2.0m, X_FRD = 0)!
    {
        TargetBodyFRD t = SyntheticTargetGen::computeBodyFRD(-2.0f, 0.0f, -10.0f, 0.0f, 0.0f, kPi * 0.5f, 0.0f, 0.0f, 0.0f);
        require(t.valid, "Case Yaw=90deg must be valid");
        require(approx(t.xFwdM, 0.0f, 1e-3f), "Case Yaw=90deg: xFwdM must be 0.0");
        require(approx(t.yRightM, -2.0f, 1e-3f), "Case Yaw=90deg: yRightM must be -2.0 (Left)");
        require(approx(t.zDownM, +10.0f, 1e-3f), "Case Yaw=90deg: zDownM must be +10.0");
    }

    // 6. Kiểm chứng khi Drone đã chạm đất hoặc bàn đáp ở phía trên (zDown <= 0) => valid = false
    {
        TargetBodyFRD t = SyntheticTargetGen::computeBodyFRD(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        require(!t.valid, "Zero altitude target must be marked invalid");
    }

    std::cout << "[PASS] Tất cả 6 bài kiểm chứng hệ trục BODY_FRD (Trước/Sau/Phải/Trái/Yaw90/ZeroAlt) đều chính xác 100%!" << std::endl;
    return 0;
}
