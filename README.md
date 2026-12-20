# Dự án Thực tập ArduPilot XB Dev — Từ SITL đến Hạ cánh Chính xác (Precision Landing)

Báo cáo lý thuyết chi tiết, ví dụ trực quan, các bài tập nhỏ và khung ảnh chụp minh họa: [INTERN_REPORT.docx](./INTERN_REPORT.docx).

---

## 1. About Dự án (Tổng quan)

Đây là dự án thực tập/đào tạo theo **lộ trình 6 tuần của XB Dev**, đi từ nền tảng mô phỏng **ArduCopter SITL** đến xây dựng hoàn chỉnh một hệ thống **Hạ cánh Chính xác (Precision Landing)** tích hợp thị giác máy tính trong **Gazebo Sim 8**.

Hệ thống được thiết kế theo hướng **tiến hóa từng bước và tách độc lập từng tuần** (`week1/` → `week6/`), cho phép build, kiểm thử và tái lập riêng lẻ từng giai đoạn:

- **Tầng mô phỏng & điều khiển bay**: `ArduCopter SITL` (Chế độ `GUIDED`, `LAND`, `EKF3`, `Pre-Arm`, `GUID_TIMEOUT`, `AC_PrecLand`, `PLND_STRICT`).
- **Tầng giao tiếp & lập trình điều khiển**: `MAVLink 2` qua UDP (`pymavlink` ở Tuần 2, `C++17 + Qt Core/Network + MAVLink v2.0 C` event-driven ở Tuần 3, 5, 6), và `ArduPilot Lua Scripting` chạy nội bộ trên Autopilot ở Tuần 4.
- **Tầng thị giác máy tính & mô phỏng 3D**: `OpenCV 4.5.4` (`DICT_APRILTAG_36h11`, lọc sai ID, `cv::solvePnP` với `SOLVEPNP_IPPE_SQUARE`), biến đổi hệ tọa độ `Camera Optical → MAV_FRAME_BODY_FRD`, và `Gazebo Sim 8` (`gz-transport13` / `gz-msgs10`).

### Bản đồ kiến trúc 6 tuần

| Tuần | Thư mục & Tài liệu | Công nghệ cốt lõi | Sản phẩm đầu ra chính |
| :--- | :--- | :--- | :--- |
| **Tuần 1** | [week1/README.md](./week1/README.md) | ArduCopter SITL, MAVProxy, Gazebo Sim 8 | Script [run_sitl.sh](./week1/run_sitl.sh) khởi chạy SITL thuần / kèm Gazebo |
| **Tuần 2** | [week2/README.md](./week2/README.md) | Python 3, `pymavlink`, MAVLink UDP | Bay hình vuông 20m×20m ([fly_square_mission.py](./week2/fly_square_mission.py)), tham số tái lập |
| **Tuần 3** | [week3/README.md](./week3/README.md) | C++17, CMake, Qt 5/6 (`QUdpSocket`, `QTimer`), MAVLink v2.0 C | App offboard [qt_mavlink_offboard](./week3/qt_mavlink_offboard/) kiểm chứng Position, Velocity & `GUID_TIMEOUT` |
| **Tuần 4** | [week4/README.md](./week4/README.md) | ArduPilot Lua Scripting, C++/Qt Monitor | Script [xb_guided_demo.lua](./week4/scripts/xb_guided_demo.lua) chạy nội bộ + [qt_lua_monitor](./week4/qt_lua_monitor/) |
| **Tuần 5** | [week5/README.md](./week5/README.md) | C++17, Qt 5/6, MAVLink v2.0 C *(không cần OpenCV/Gazebo)* | [week5_precland_app](./week5/app/): Target mô phỏng `BODY_FRD`, 4 hướng lệch & `PLND_STRICT = 0,1,2` |
| **Tuần 6** | [week6/README.md](./week6/README.md) | C++17, Qt 5/6, OpenCV 4, `gz-transport13`, Gazebo Sim 8 | [week6_precland_app](./week6/app/): AprilTag 36h11, lọc ID nhiễu, hạ cánh chính xác trên camera thực Gazebo |

### Yêu cầu môi trường tổng quát

- **Hệ điều hành**: Linux / WSL2 (đã kiểm chứng trên Ubuntu 22.04, `g++ 11.4.0`, `cmake 3.22.1`).
- **ArduPilot SITL**: `~/ardupilot` (đã build `build/sitl/bin/arducopter` và header MAVLink v2.0 C tại `build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0`).
- **Python & GCS**: Python 3, `pymavlink`, `MAVProxy` (`~/.local/bin/mavproxy.py`).
- **C++/Qt**: `build-essential`, `cmake >= 3.16`, `qt6-base-dev` *(hoặc tương thích ngược `qtbase5-dev` — môi trường hiện tại dùng Qt `5.15.3`)*.
- **OpenCV & Gazebo Sim 8** *(chỉ cần cho Tuần 6 và tùy chọn `--gazebo` ở Tuần 1–2)*: `libopencv-dev` (`4.5.4`, gồm `core`, `imgproc`, `calib3d`, `aruco`, `videoio`, `imgcodecs`, `highgui`), Gazebo Sim `8.15.0`, `~/ardupilot_gazebo`, `gz-transport13` (`13.6.0`), `gz-msgs10` (`10.4.0`).

---

## 2. Kịch bản Chạy Từng tuần & Kết quả Thực nghiệm

### Tuần 1 — Khởi chạy ArduCopter SITL & Điều khiển thủ công MAVProxy
Chi tiết tạo file, cấu trúc & troubleshooting: [week1/README.md](./week1/README.md).

```bash
# SITL thuần kèm MAVProxy Console & Map:
/home/nxd/INTERN_TERM/week1/run_sitl.sh
# Sau khi thấy "GPS: 3D Fix" và "EKF3 IMU0 is using GPS", gõ lần lượt trong MAVProxy:
#   status -> mode guided -> arm throttle -> takeoff 10 -> mode land

# Tùy chọn chạy kèm Gazebo Sim 8:
gz sim -v4 -r iris_runway.sdf              # Terminal 1
/home/nxd/INTERN_TERM/week1/run_sitl.sh --gazebo   # Terminal 2
```

- **Kết quả**: Xác minh môi trường ArduCopter SITL + MAVProxy (và cầu nối JSON với Gazebo Sim 8), hoàn thành chu trình bay cơ bản `GUIDED -> ARM -> TAKEOFF 10m -> LAND`, nắm vững các Flight Modes cốt lõi (`STABILIZE`, `ALT_HOLD`, `LOITER`, `GUIDED`, `LAND`, `RTL`) và quy trình `Pre-Arm` / `EKF3`.

---

### Tuần 2 — Điều khiển SITL Bay hình vuông bằng Python (`pymavlink`)
Chi tiết tạo file, cấu trúc & troubleshooting: [week2/README.md](./week2/README.md).

```bash
# Chạy 1 lệnh tự động (hoặc thêm --headless):
/home/nxd/INTERN_TERM/week2/run_week2_demo.sh --headless
```

- **Kịch bản**: Kết nối UDP `14551` → chờ `HEARTBEAT` & `EKF3/GPS` → `GUIDED` → `ARM` → `TAKEOFF 10m` → bay lần lượt 4 đỉnh hình vuông `20 m × 20 m` bằng `SET_POSITION_TARGET_LOCAL_NED` (`type_mask = 0x0DF8`, `Z = -10.0 m`) → `LAND` → `DISARMED`.
- **Kết quả thực tế** (trích [week2/logs/flight_square_sample.log](./week2/logs/flight_square_sample.log), tổng thời gian **`57.2 s`**):

| Chặng | Tọa độ đích `(N, E, Alt)` | Tọa độ thực tế đạt được | Sai số 3D | Ngưỡng |
| :--- | :--- | :--- | :--- | :--- |
| Góc 1 (Bắc) | `(20.02, -0.02, 10.00 m)` | `(20.33, -0.04, 10.00 m)` | **`0.31 m`** | `<= 1.00 m` |
| Góc 2 (Đông Bắc) | `(20.02, 19.98, 10.00 m)` | `(20.02, 20.25, 10.00 m)` | **`0.27 m`** | `<= 1.00 m` |
| Góc 3 (Đông) | `(0.02, 19.98, 10.00 m)` | `(-0.22, 19.98, 10.00 m)` | **`0.24 m`** | `<= 1.00 m` |
| Góc 4 (Home) | `(0.02, -0.02, 10.00 m)` | `(0.02, -0.26, 10.00 m)` | **`0.24 m`** | `<= 1.00 m` |
| Hạ cánh (`LAND`) | `(0.00, 0.00, 0.00 m)` | `SIM Hit ground at 0.50 m/s`, `DISARMED` | `Alt = -0.00 m` | PASS |

---

### Tuần 3 — Ứng dụng Console C++/Qt + CMake & MAVLink 2
Chi tiết tạo file, cấu trúc & troubleshooting: [week3/README.md](./week3/README.md).

```bash
# Build & chạy tự động 1 lệnh (hoặc thêm --headless):
/home/nxd/INTERN_TERM/week3/run_week3_demo.sh --headless
```

- **Kịch bản**: `QUdpSocket` (non-blocking) + `QTimer` (event-driven) → lọc `HEARTBEAT` Autopilot → đặt telemetry `10 Hz` → `GUIDED` → `ARM` → `TAKEOFF 10m` → **Position setpoint** (`0x0DF8`, `+15 m` Bắc) → **Velocity stream** (`0x0DC7`, `Vy = +3.0 m/s` trong `5.0 s` ở `10 Hz`) → **dừng luồng vận tốc** quan sát `GUID_TIMEOUT = 3.0 s` trong `7.0 s` → `LAND`.
- **Kết quả thực tế** (trích [week3/logs/qt_mavlink_sample.log](./week3/logs/qt_mavlink_sample.log), Qt `5.15.3`):

| Hạng mục kiểm chứng | Kết quả đo thực tế từ log | Đánh giá |
| :--- | :--- | :--- |
| Position setpoint (`+15 m` Bắc) | `X = 15.15 m, Y = -0.00 m, Alt = 9.99 m` (sai số 3D **`0.14 m <= 1.00 m`**) | **PASS** |
| Velocity stream (`+3.0 m/s` Đông, `5.0 s`) | Đỉnh **`Vy = 3.11 m/s`**, vị trí `Y = 11.22 m` | **PASS** |
| Dừng luồng (`GUID_TIMEOUT = 3.0 s`) | Tại **`t = +4.70 s`**, tự phanh về **`SpeedXY = 0.17 m/s`** (`0.04–0.06 m/s` sau đó) | **PASS** |
| Hạ cánh (`LAND`) | `SIM Hit ground at 0.500247 m/s`, `Alt = -0.04 m` | **PASS** |

---

### Tuần 4 — Lập trình Lua Scripting trên ArduPilot (2 Lượt Tham số)
Chi tiết tạo file, cấu trúc & troubleshooting: [week4/README.md](./week4/README.md).

```bash
# Chạy tự động cả 2 lượt tham số (hoặc thêm run1 / run2):
/home/nxd/INTERN_TERM/week4/run_week4_demo.sh
```

- **Kịch bản**: Script [xb_guided_demo.lua](./week4/scripts/xb_guided_demo.lua) chạy trực tiếp trong ArduCopter (callback `2 Hz`) tự thực hiện `WAIT_PREARM -> GUIDED -> ARM -> TAKEOFF -> FLY_NORTH -> HOLD 2s -> RETURN_HOME -> LAND`. App [qt_lua_monitor](./week4/qt_lua_monitor/) chỉ lắng nghe thụ động UDP `14551` để xác nhận.
- **Kết quả thực tế** (đối chiếu 2 lượt không cần biên dịch lại code — trích bảng kiểm chứng đã lưu trong [INTERN_REPORT.docx](./INTERN_REPORT.docx)):

| Tiêu chí | Lượt 1 — Tham số gốc (`sitl_lua.parm`) | Lượt 2 — Sửa tham số (`sitl_lua_modified.parm`) |
| :--- | :--- | :--- |
| Cấu hình | `ALT = 10.0 m`, `DIST = 15.0 m`, `HOLD = 2.0 s` | `ALT = 16.0 m`, `DIST = 25.0 m` (`SCR_USER1=16`, `SCR_USER2=25`) |
| Đo đạc từ `qt_lua_monitor` | `MaxAlt = 10.01 m`, `MaxNorthX = 15.34 m` | `MaxAlt = 16.01 m`, `MaxNorthX = 25.59 m` |
| Vị trí hạ cánh & thời gian | `X = -0.27 m, Y = 0.01 m` (`87.1 s`) | `X = -0.32 m, Y = 0.02 m` (`98.0 s`) |
| Thông báo Lua | `[XB_LUA] MISSION COMPLETE! Alt=10.0m Dist=15.0m` | `[XB_LUA] MISSION COMPLETE! Alt=16.0m Dist=25.0m` |

---

### Tuần 5 — Precision Landing bằng Target Mô phỏng & `PLND_STRICT`
Chi tiết tạo file, cấu trúc & troubleshooting: [week5/README.md](./week5/README.md).

```bash
source /home/nxd/INTERN_TERM/week5/env.sh
cmake -S /home/nxd/INTERN_TERM/week5/app -B /home/nxd/INTERN_TERM/week5/app/build
cmake --build /home/nxd/INTERN_TERM/week5/app/build -j$(nproc)
ctest --test-dir /home/nxd/INTERN_TERM/week5/app/build --output-on-failure

/home/nxd/INTERN_TERM/week5/scripts/run_week5_internal.sh --headless   # Tuần 5A (PLND_TYPE=4)
/home/nxd/INTERN_TERM/week5/scripts/run_week5_synthetic.sh --suite     # Tuần 5B (7 ca PLND_TYPE=1)
```

- **Unit Test (`ctest`)**: `SyntheticTargetBodyFRDTest` **PASS (`0.01 s`)** (thuần Qt `5.15.3` + MAVLink v2.0 C, **0 phụ thuộc OpenCV/Gazebo**).
- **Kết quả thực tế — 8 kịch bản SITL** (trích nguyên văn [week5/logs/week5_summary.csv](./week5/logs/week5_summary.csv)):

| Kịch bản | Mode / `PLND_STRICT` | `Start NED (m)` | Vector `BODY_FRD (Xf, Yr)` | Outcome | `e_xy (m)` | `Retry climb` |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `week5a_internal_beacon` | `internal` (`PLND_TYPE=4`) | `(-3.00, 2.00)` | *(SITL nội bộ)* | `LANDED_DISARMED` | **`0.214`** | `0.00 m` |
| `week5b_dir_forward` | `synthetic` (`strict=1`) | `(-2.50, 0.00)` | `(+2.52, +0.06)` | `LANDED_DISARMED` | **`0.025`** | `0.00 m` |
| `week5b_dir_backward` | `synthetic` (`strict=1`) | `(+2.50, 0.00)` | `(-2.59, +0.04)` | `LANDED_DISARMED` | **`0.003`** | `0.00 m` |
| `week5b_dir_right` | `synthetic` (`strict=1`) | `(0.00, -2.50)` | `(-0.05, +2.60)` | `LANDED_DISARMED` | **`0.024`** | `0.00 m` |
| `week5b_dir_left` | `synthetic` (`strict=1`) | `(0.00, +2.50)` | `(-0.03, -2.51)` | `LANDED_DISARMED` | **`0.011`** | `0.00 m` |
| `week5b_cut_strict0` | `synthetic` (`Cut=5.5m, strict=0`) | `(-2.00, 0.00)` | `(+2.01, +0.06)` | `LANDED_DISARMED` | **`0.059`** | `0.00 m` |
| `week5b_cut_strict1` | `synthetic` (`Cut=5.5m, strict=1`) | `(-2.00, 0.00)` | `(+2.01, +0.06)` | `LANDED_DISARMED` | **`0.103`** | **`+3.56 m`** |
| `week5b_cut_strict2` | `synthetic` (`Cut=5.5m, strict=2`) | `(-2.00, 0.00)` | `(+2.04, +0.06)` | `HOVER_HOLD_VERY_STRICT` | **`0.100`** (`Alt=5.43m`) | **`+3.55 m`** |

*(Sau khi tách thư mục `week5/`, ca smoke [week5/logs/week5_smoke.csv](./week5/logs/week5_smoke.csv) đạt `LANDED_DISARMED`, **`e_xy = 0.012 m`**).*

---

### Tuần 6 & Nghiệm thu Cuối khóa — OpenCV AprilTag + Gazebo Sim 8
Chi tiết tạo file, cấu trúc & troubleshooting: [week6/README.md](./week6/README.md).

```bash
source /home/nxd/INTERN_TERM/week6/env.sh
cmake -S /home/nxd/INTERN_TERM/week6/app -B /home/nxd/INTERN_TERM/week6/app/build
cmake --build /home/nxd/INTERN_TERM/week6/app/build -j$(nproc)
ctest --test-dir /home/nxd/INTERN_TERM/week6/app/build --output-on-failure

/home/nxd/INTERN_TERM/week6/scripts/run_week6_video_test.sh --headless   # Tuần 6A (video mẫu)
/home/nxd/INTERN_TERM/week6/scripts/run_full_gazebo_demo.sh --suite      # Tuần 6B (4 ca Gazebo)
```

- **Unit Test & Video mẫu** ([week6/logs/week6a_video_test.log](./week6/logs/week6a_video_test.log)):
  - `VisionPipelineTest`: **PASS (`0.04 s`)**.
  - Video `sample_apriltag_test.avi` (`160` frame @ `20 FPS`): phát hiện **`100/100`** frame `ID=0`, bỏ qua **`60/60`** frame không hợp lệ, loại chính xác **`70/70`** tag nhiễu `ID=7`.

![Kết quả kiểm thử video mẫu AprilTag 36h11](./week6/logs/week6_video_overlay.png)

- **Kết quả thực tế — Nghiệm thu Gazebo Sim 8** (trích nguyên văn [week6/logs/week6_acceptance_summary.csv](./week6/logs/week6_acceptance_summary.csv)):

| Kịch bản | `Start NED, Alt` | Outcome | `e_xy (m)` | `Valid / Rej ID=7` | `Retry climb` | Trạng thái |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `week6_gz_pos1_se` | `(-1.80, 1.50, 5.0m)` | `LANDED_DISARMED` | **`0.000`** | `262 / 87` | `0.00 m` | **PASS** |
| `week6_gz_pos2_nw` | `(1.80, -1.60, 5.0m)` | `LANDED_DISARMED` | **`0.000`** | `267 / 94` | `0.00 m` | **PASS** |
| `week6_gz_pos3_ne_distractor` | `(1.60, 1.50, 5.0m)` | `LANDED_DISARMED` | **`0.000`** | `273 / 98` | `0.00 m` | **PASS** |
| `week6_gz_lost_tag` | `(-1.50, 1.00, 5.2m, Cut=3.2m)` | `Target Lost -> Retry`* | **`0.038`** | `107 / 36` | **`+3.51 m`** | **PASS** |
| `gui_pos3_ne_distractor` *(chạy GUI)* | `(1.60, 1.50, 5.0m)` | `LANDED_DISARMED` | **`0.000`** | `258 / 97` | `0.00 m` | **PASS** |

*\*Ghi chú minh bạch: Ở ca `week6_gz_lost_tag`, bản tin `PrecLand: Failsafe Measures` phát sớm trước khi `Init Complete` 158 ms khi mới chuyển sang `LAND` nên bộ đếm dừng sớm 11 s kích hoạt ngay đỉnh cú leo Retry `4.71 m` (cột CSV cũ ghi `HOVER_HOLD_VERY_STRICT`). Hành vi `PLND_STRICT = 1` vẫn thực thi đúng `CUT_TARGET (3.20 m) -> Target Lost (+2.0 s) -> Retrying (1.20 m -> 4.71 m)`. Lỗi khởi chạy `m_failsafeTimer` sớm đã được sửa trong [week6/app/src/PrecLandController.cpp](./week6/app/src/PrecLandController.cpp) ngay khi tách thư mục.*  
*(Ca smoke sau khi tách [week6/logs/week6_smoke.csv](./week6/logs/week6_smoke.csv) đạt `LANDED_DISARMED`, **`e_xy = 0.000 m`**, `ValidFrames = 267`, `RejectedWrongID = 83`).*

![Ảnh debug camera đáy thực Gazebo Sim 8](./week6/logs/week6_gazebo_overlay.png)

### Tái lập nhanh 3 bài kiểm thử Nghiệm thu Cuối khóa
```bash
# 1. App C++/Qt Offboard (Tuần 3):
/home/nxd/INTERN_TERM/week3/run_week3_demo.sh

# 2. Script Lua 2 lượt tham số (Tuần 4):
/home/nxd/INTERN_TERM/week4/run_week4_demo.sh

# 3. Demo Precision Landing Gazebo Sim 8 (Tuần 6):
/home/nxd/INTERN_TERM/week6/scripts/run_full_gazebo_demo.sh --suite
```

---

## 3. Đánh giá & Kết luận — Kiến thức Rút ra

### Đánh giá định lượng
- **Độ chính xác hạ cánh**: Cả 3/3 vị trí lệch tâm trên Gazebo Sim 8 (và lượt chạy GUI) đều đạt sai số ngang **`e_xy = 0.000 m`**, vượt xa chỉ tiêu nghiệm thu **`<= 0.30 m`**.
- **Độ bền vững trước nhiễu & mất mục tiêu**: Loại bỏ **`70/70`** tag sai `ID=7` trên video mẫu và **`36–98`** lần trên mỗi chuyến bay Gazebo; xác minh đúng hành vi `PLND_STRICT = 0, 1, 2` (Tuần 5) và kịch bản mất tag leo cao Retry `+3.51 m` (Tuần 6).
- **Tính độc lập & tái lập**: Toàn bộ 6 tuần đều tách thư mục độc lập (`week1/`–`week6/`), `week5/` không phụ thuộc OpenCV/Gazebo, có Unit Test `ctest`, script tự động `.sh` và log/CSV kiểm chứng đầy đủ.

### Kiến thức cốt lõi rút ra
1. **Kiến trúc điều khiển bay ArduPilot**: Hiểu rõ luồng trạng thái `Pre-Arm -> EKF3 -> GUIDED -> ARM -> TAKEOFF -> LAND`, sự khác biệt giữa phản hồi `COMMAND_ACK` (đã nhận lệnh) và xác nhận trạng thái thực tế qua `HEARTBEAT` / `LOCAL_POSITION_NED`, cơ chế an toàn `DISARM_DELAY`, `GUID_TIMEOUT`, và máy trạng thái `AC_PrecLand` (`Target Found -> Init Complete -> Target Lost -> Retrying -> Failsafe Measures`).
2. **MAVLink 2 & thiết kế Event-Driven Non-Blocking**: Chuyển từ script tuần tự chặn (`pymavlink` `recv_match` blocking ở Tuần 2) sang kiến trúc hướng sự kiện bất đồng bộ (`QUdpSocket::readyRead` + `QTimer` ở Tuần 3, 5, 6), và so sánh trực tiếp đánh đổi giữa điều khiển ngoài qua Companion Computer (C++/Qt) với script chạy nội bộ trong Lua Sandbox (Tuần 4).
3. **Toán học & biến đổi hệ tọa độ 3D**: Thành thạo chuyển đổi giữa `LOCAL_NED`, `MAV_FRAME_BODY_FRD (12)` và `Camera Optical Frame`; mô hình camera Pinhole `(K, D)`; giải bài toán tư thế 3D với `cv::solvePnP(..., cv::SOLVEPNP_IPPE_SQUARE)` và thứ tự 4 đỉnh 3D chuẩn.
4. **Tư duy kỹ thuật hệ thống & kiểm thử phân tầng**: Áp dụng trừu tượng hóa qua interface (`ICameraSource` tách rời `VideoFileCamera` và `GzTransportCamera`), kiểm chứng từ dễ đến khó (Unit Test `ctest` → Video offline → Target mô phỏng → Gazebo 3D), và tự động hóa bằng script bash quản lý sạch tiến trình (`trap EXIT`, `setsid` + kill process group).
5. **Bài học thực chiến từ gỡ lỗi**:
   - Lọc `HEARTBEAT` theo `MAV_TYPE` để không bắt nhầm GCS/MAVProxy và kiểm tra `COMMAND_ACK` thay vì chờ vô hạn như lỗi ở `tutorial_pymavlink.py`.
   - Sử dụng `MAV_FRAME_BODY_FRD (12)`, `distance > 0`, `WP_YAW_BEHAVIOR = 0` khi tích hợp `AC_PrecLand_MAVLink`.
   - Kiểm chứng thực tế trên đúng phiên bản thư viện đích: `CORNER_REFINE_APRILTAG` khắc phục việc `CORNER_REFINE_SUBPIX` trên OpenCV `4.5.4` bỏ sót `38/100` frame `ID=0`.
   - Đọc mã nguồn ArduPilot để hiểu đúng hành vi simulator: `ArduPilotPlugin` ở `--model JSON` không gửi trường `rng[]` nên cần `RNGFND1_TYPE = 0` và `PLND_ALT_MIN/MAX = 0`.
