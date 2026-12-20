# Tuần 5 — Precision Landing bằng Target Mô phỏng & `PLND_STRICT`

← Quay về [README.md gốc](../README.md) | Báo cáo chi tiết: [INTERN_REPORT.docx](../INTERN_REPORT.docx)

Thư mục độc lập cho **Tuần 5**, chỉ phụ thuộc **Qt 5/6 (`Core`, `Network`)** và **MAVLink v2.0 C** (**không phụ thuộc OpenCV hay Gazebo**). Mục tiêu của tuần này là kiểm chứng toàn bộ **logic điều khiển Hạ cánh Chính xác (`AC_PrecLand`)**, hệ trục **`MAV_FRAME_BODY_FRD (12)`** và máy trạng thái **an toàn khi mất mục tiêu (`PLND_STRICT = 0, 1, 2`)** bằng nguồn mục tiêu toán học trước khi ghép camera thật ở Tuần 6.

---

## 1. Thao tác từng bước tạo file (Blueprint theo thứ tự phụ thuộc)

### Bước 1 — Tạo cấu trúc thư mục & [env.sh](./env.sh)
```bash
mkdir -p /home/nxd/INTERN_TERM/week5/{config,scripts,logs,app/{include,src,tests}}
```
- Tạo [env.sh](./env.sh): xuất `WEEK5_ROOT`, `ARDUPILOT_DIR="$HOME/ardupilot"`, và bổ sung `~/.local/bin` vào `PATH`.

### Bước 2 — Tạo 2 file tham số SITL trong `config/`
- [config/sitl_plnd_internal.parm](./config/sitl_plnd_internal.parm) *(Tuần 5A)*: `PLND_ENABLED 1`, `PLND_TYPE 4` (backend SITL nội bộ), `SIM_PLD_ENABLE 1`, `RNGFND1_TYPE 100`.
- [config/sitl_plnd_mavlink.parm](./config/sitl_plnd_mavlink.parm) *(Tuần 5B)*:
  - `PLND_ENABLED 1`, **`PLND_TYPE 1`** (nhận MAVLink `LANDING_TARGET`), `SIM_PLD_ENABLE 0`.
  - **`RNGFND1_TYPE 100`** (rangefinder mô phỏng để `AC_PrecLand::check_if_sensor_in_range()` kích hoạt đúng máy trạng thái `PLND_STRICT`).
  - **`WP_YAW_BEHAVIOR 0`** (giữ cố định mũi Drone hướng Bắc để tách bạch 4 trục Trước/Sau/Phải/Trái).
  - `PLND_TIMEOUT 2.0`, `PLND_RET_MAX 1`, `PLND_ALT_MIN 0.75`, `PLND_ALT_MAX 14.0`, `SR0/SR1_POSITION 20`.

### Bước 3 — Tạo các module C++ theo thứ tự từ lõi ra ngoài
1. [app/include/Types.h](./app/include/Types.h): Định nghĩa hằng Flight Mode (`kModeGuided=4`, `kModeLand=9`), struct `TargetBodyFRD`, `VehicleTelemetry`, và `RunConfig` (chỉ 2 mode: `internal | synthetic`).
2. [app/include/MavlinkNode.h](./app/include/MavlinkNode.h) & [app/src/MavlinkNode.cpp](./app/src/MavlinkNode.cpp): Giao tiếp UDP MAVLink 2, đóng gói **`LANDING_TARGET` (ID 149)** theo đúng yêu cầu mã nguồn ArduPilot:
   ```cpp
   // AC_PrecLand_MAVLink.cpp: bắt buộc frame BODY_FRD (12) và distance > 0 khi position_valid = 1
   msg.frame = MAV_FRAME_BODY_FRD;
   msg.position_valid = 1;
   msg.x = target.xFwdM; msg.y = target.yRightM; msg.z = target.zDownM;
   msg.distance = target.distanceM; // > 0
   ```
3. [app/include/SyntheticTargetGen.h](./app/include/SyntheticTargetGen.h) & [app/src/SyntheticTargetGen.cpp](./app/src/SyntheticTargetGen.cpp): Biến đổi vector sai lệch `Pad - Drone` từ `LOCAL_NED` sang `BODY_FRD` bằng ma trận xoay Euler nghịch đảo `(roll, pitch, yaw)`.
4. [app/include/PrecLandController.h](./app/include/PrecLandController.h) & [app/src/PrecLandController.cpp](./app/src/PrecLandController.cpp): FSM 10 trạng thái (`WAIT_HEARTBEAT` → ... → `PRE_LAND_TARGET_LOCK` → `SET_MODE_LAND` → `LAND_TRACKING` → `DONE`), phát `LANDING_TARGET` ở `20 Hz`, hỗ trợ ngắt luồng ở độ cao `cutTargetAltM`, ghi đè `PLND_STRICT` qua `PARAM_SET` và xuất CSV 19 cột. *(Đã sửa `m_failsafeTimer` chỉ khởi chạy sau khi `m_targetCutTriggered == true`.)*
5. [app/src/main.cpp](./app/src/main.cpp): `QCoreApplication` + `QCommandLineParser` cho `week5_precland_app`.
6. [app/tests/test_synthetic_target.cpp](./app/tests/test_synthetic_target.cpp): Unit Test `CTest` kiểm chứng dấu `BODY_FRD` (6 trường hợp).
7. [app/CMakeLists.txt](./app/CMakeLists.txt): Build thư viện tĩnh `week5_precland_core`, binary `week5_precland_app`, và `SyntheticTargetBodyFRDTest` (**không có `find_package(OpenCV)` hay `find_package(gz-*)`**).

### Bước 4 — Tạo script chạy & cấp quyền thực thi
- [scripts/run_week5_internal.sh](./scripts/run_week5_internal.sh): Chạy Tuần 5A (`PLND_TYPE=4`, hỗ trợ `--headless` / GUI).
- [scripts/run_week5_synthetic.sh](./scripts/run_week5_synthetic.sh): Chạy Tuần 5B (`--suite` chạy song song 2 đợt gồm 4 hướng lệch + 3 ca `PLND_STRICT=0,1,2`; `--smoke` chạy 1 ca `forward` ghi ra CSV riêng; hoặc tên ca GUI lẻ).
```bash
chmod +x /home/nxd/INTERN_TERM/week5/env.sh /home/nxd/INTERN_TERM/week5/scripts/*.sh
```

---

## 2. Cấu trúc & Chức năng từng Module

```text
week5/
├── README.md
├── env.sh                                # Thiết lập WEEK5_ROOT, ARDUPILOT_DIR, PATH
├── config/
│   ├── sitl_plnd_internal.parm           # Tuần 5A: PLND_TYPE=4, SIM_PLD_ENABLE=1
│   └── sitl_plnd_mavlink.parm            # Tuần 5B: PLND_TYPE=1, RNGFND1_TYPE=100, WP_YAW_BEHAVIOR=0
├── app/
│   ├── CMakeLists.txt                    # Thuần Qt + MAVLink (0 OpenCV/Gazebo)
│   ├── include/ (Types.h, MavlinkNode.h, SyntheticTargetGen.h, PrecLandController.h)
│   ├── src/ (main.cpp, MavlinkNode.cpp, SyntheticTargetGen.cpp, PrecLandController.cpp)
│   └── tests/test_synthetic_target.cpp   # CTest: SyntheticTargetBodyFRDTest
├── scripts/
│   ├── run_week5_internal.sh             # Chạy Tuần 5A (headless / GUI)
│   └── run_week5_synthetic.sh            # Chạy Tuần 5B (--suite | --smoke | từng ca GUI)
└── logs/
    ├── week5_summary.csv                 # Bảng tổng hợp 8 kịch bản đã kiểm chứng
    ├── week5_smoke.csv                   # Kết quả smoke test sau khi tách thư mục
    └── week5*.log / sitl_week5*.log      # Log chi tiết từng chuyến bay
```

---

## 3. Setup, Cách chạy & Kết quả

### Build & Unit Test (`BODY_FRD`)
```bash
source /home/nxd/INTERN_TERM/week5/env.sh
cmake -S /home/nxd/INTERN_TERM/week5/app -B /home/nxd/INTERN_TERM/week5/app/build
cmake --build /home/nxd/INTERN_TERM/week5/app/build -j$(nproc)
ctest --test-dir /home/nxd/INTERN_TERM/week5/app/build --output-on-failure
```

### Chạy Tuần 5A (`PLND_TYPE = 4`)
```bash
/home/nxd/INTERN_TERM/week5/scripts/run_week5_internal.sh             # Kèm MAVProxy GUI
/home/nxd/INTERN_TERM/week5/scripts/run_week5_internal.sh --headless  # Không GUI
```

### Chạy Tuần 5B (`PLND_TYPE = 1`, 4 hướng lệch & `PLND_STRICT = 0, 1, 2`)
```bash
# Trọn bộ 7 kịch bản headless (xuất logs/week5_summary.csv):
/home/nxd/INTERN_TERM/week5/scripts/run_week5_synthetic.sh --suite

# Smoke test nhanh 1 ca headless (forward, không ghi đè week5_summary.csv):
/home/nxd/INTERN_TERM/week5/scripts/run_week5_synthetic.sh --smoke

# Chạy trực quan kèm MAVProxy Map (forward | backward | right | left | cut_strict0 | cut_strict1 | cut_strict2):
/home/nxd/INTERN_TERM/week5/scripts/run_week5_synthetic.sh forward
/home/nxd/INTERN_TERM/week5/scripts/run_week5_synthetic.sh cut_strict1
/home/nxd/INTERN_TERM/week5/scripts/run_week5_synthetic.sh cut_strict2
```

### Kết quả thực tế
- **`ctest`**: `SyntheticTargetBodyFRDTest` — **1/1 PASS (`0.01 s`)**.
- **Smoke sau khi tách** ([logs/week5_smoke.csv](./logs/week5_smoke.csv)): `week5_smoke_forward`, `LANDED_DISARMED`, **`e_xy = 0.012 m`** (**PASS**).
- **8 kịch bản SITL** (trích nguyên văn [logs/week5_summary.csv](./logs/week5_summary.csv)):

| `case_name` | `mode` | `start (N, E)` | `init_frd (X, Y)` | `cut_alt` | `strict` | `outcome` | `e_xy (m)` | `retry_climb` |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `week5a_internal_beacon` | `internal` | `(-3.00, 2.00)` | *(nội bộ)* | `-1.0` | `-1` | `LANDED_DISARMED` | **`0.214`** | `0.00 m` |
| `week5b_dir_forward` | `synthetic` | `(-2.50, 0.00)` | `(+2.52, +0.06)` | `-1.0` | `1` | `LANDED_DISARMED` | **`0.025`** | `0.00 m` |
| `week5b_dir_backward` | `synthetic` | `(+2.50, 0.00)` | `(-2.59, +0.04)` | `-1.0` | `1` | `LANDED_DISARMED` | **`0.003`** | `0.00 m` |
| `week5b_dir_right` | `synthetic` | `(0.00, -2.50)` | `(-0.05, +2.60)` | `-1.0` | `1` | `LANDED_DISARMED` | **`0.024`** | `0.00 m` |
| `week5b_dir_left` | `synthetic` | `(0.00, +2.50)` | `(-0.03, -2.51)` | `-1.0` | `1` | `LANDED_DISARMED` | **`0.011`** | `0.00 m` |
| `week5b_cut_strict0` | `synthetic` | `(-2.00, 0.00)` | `(+2.01, +0.06)` | `5.5` | `0` | `LANDED_DISARMED` | **`0.059`** | `0.00 m` |
| `week5b_cut_strict1` | `synthetic` | `(-2.00, 0.00)` | `(+2.01, +0.06)` | `5.5` | `1` | `LANDED_DISARMED` | **`0.103`** | **`+3.56 m`** |
| `week5b_cut_strict2` | `synthetic` | `(-2.00, 0.00)` | `(+2.04, +0.06)` | `5.5` | `2` | `HOVER_HOLD_VERY_STRICT` | **`0.100`** (`Alt=5.43m`) | **`+3.55 m`** |

---

## 4. Troubleshooting — Các lỗi thực tế đã gặp & cách khắc phục

| Hiện tượng lỗi | Nguyên nhân | Cách khắc phục |
| :--- | :--- | :--- |
| ArduCopter bỏ qua hoàn toàn gói `LANDING_TARGET` (không báo `PrecLand: Target Found`) | Gửi sai `frame` (không phải `MAV_FRAME_BODY_FRD = 12` hoặc `LOCAL_FRD = 20`) hoặc đặt `distance <= 0` khi `position_valid = 1`. | Đối chiếu `AC_PrecLand_MAVLink.cpp`: luôn đặt `frame = MAV_FRAME_BODY_FRD`, `position_valid = 1` và `distance = norm(x, y, z) > 0`. |
| Cắt luồng target nhưng `PLND_STRICT = 1/2` không kích hoạt leo cao `Retrying` | Chưa bật `RNGFND1_TYPE = 100` (hoặc `PLND_ALT_MIN/MAX` không khớp độ cao) khiến `check_if_sensor_in_range()` trả về `false`. | Bật `RNGFND1_TYPE 100` trong [sitl_plnd_mavlink.parm](./config/sitl_plnd_mavlink.parm). |
| Drone tự xoay mũi hướng về phía waypoint làm đảo dấu kiểm chứng 4 hướng `BODY_FRD` | Hành vi mặc định của `WP_YAW_BEHAVIOR` xoay mũi theo hướng bay. | Đặt `WP_YAW_BEHAVIOR 0` và khóa `yaw = 0` trong `type_mask = 0x09F8` khi bay tới điểm xuất phát lệch tâm. |
| Tranh chấp cổng UDP khi chạy song song 4 ca kiểm thử trong `--suite` | Nhiều instance `arducopter` dùng chung cổng `14551` hoặc cùng `eeprom.bin`. | Mỗi ca dùng riêng `-I<instance>`, cổng riêng (`14561/14571/14581/14591`) và thư mục `sitl_work_<case>/` độc lập. |
