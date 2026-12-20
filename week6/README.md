# Tuần 6 — OpenCV AprilTag, Gazebo Sim 8 & Nghiệm thu Cuối khóa

← Quay về [README.md gốc](../README.md) | Báo cáo chi tiết: [INTERN_REPORT.docx](../INTERN_REPORT.docx)

Thư mục độc lập tự chứa đầy đủ cho **Tuần 6**: kết nối luồng ảnh thực thời từ camera đáy **Gazebo Sim 8** (`gz-transport13`) → **OpenCV 4.5.4** nhận diện **`DICT_APRILTAG_36h11`** (lọc đúng `ID = 0`, loại tag nhiễu `ID = 7`) → **`cv::solvePnP (SOLVEPNP_IPPE_SQUARE)`** → chuyển trục `Camera Optical → MAV_FRAME_BODY_FRD` → gửi **`LANDING_TARGET` (ID 149)** tới **ArduCopter SITL (`AC_PrecLand`)**.

---

## 1. Thao tác từng bước tạo file (Blueprint theo thứ tự phụ thuộc)

### Bước 1 — Tạo cấu trúc thư mục & [env.sh](./env.sh)
```bash
mkdir -p /home/nxd/INTERN_TERM/week6/{config,scripts,logs,models,worlds,data,app/{include,src,tests,tools}}
```
- Tạo [env.sh](./env.sh): xuất `WEEK6_ROOT`, `ARDUPILOT_DIR`, `ARDUPILOT_GAZEBO_DIR`, `PATH`, **`GZ_SIM_SYSTEM_PLUGIN_PATH`** (trỏ `~/ardupilot_gazebo/build`) và **`GZ_SIM_RESOURCE_PATH`** (ưu tiên `$WEEK6_ROOT/models:$WEEK6_ROOT/worlds` trước `ardupilot_gazebo`).

### Bước 2 — Tạo file cấu hình trong `config/`
- [config/camera_and_tag.yaml](./config/camera_and_tag.yaml): Mô hình camera Pinhole `800×600`, `HFOV = 90°` → `fx = fy = 400.0 px`, `cx = 400.0`, `cy = 300.0`, `D = 0`, từ điển `DICT_APRILTAG_36h11`, `valid_tag_id = 0`, `tag_size_m = 0.40`, `cam_offset_z_frd_m = 0.05`, topic `/downward_camera/image`.
- [config/sitl_plnd_gazebo.parm](./config/sitl_plnd_gazebo.parm): Nạp **sau** `copter.parm` và `gazebo-iris.parm` để ghi đè `PLND_TYPE=3 -> 1` (MAVLink), `PLND_STRICT=1`, `SIM_PLD_ENABLE=0`, **`RNGFND1_TYPE=0`**, **`PLND_ALT_MIN=0`**, **`PLND_ALT_MAX=0`** (xem giải thích ở mục Troubleshooting), `WP_YAW_BEHAVIOR=0`.

### Bước 3 — Tạo công cụ sinh texture & video kiểm thử mẫu
- [app/tools/generate_precland_assets.cpp](./app/tools/generate_precland_assets.cpp): Dùng chính OpenCV `4.5.4` để sinh:
  - Texture `models/aruco_landing_pad/materials/textures/apriltag_36h11_id0.png` (tỷ lệ cạnh đen `800/1000 = 0.80` → trên mặt phẳng `0.50 m` cho cạnh đen đúng **`0.400 m`**).
  - Texture `models/distractor_tag_id7/materials/textures/apriltag_36h11_id7.png`.
  - Video kiểm thử mẫu [data/sample_apriltag_test.avi](./data/sample_apriltag_test.avi) (`160` frame @ `20 FPS`: 60 frame chỉ `ID=0`, 40 frame cả `ID=0` & `ID=7`, 30 frame chỉ `ID=7`, 30 frame trống).

### Bước 4 — Tạo 3 model 3D & world Gazebo Sim 8
- [models/aruco_landing_pad/](./models/aruco_landing_pad/model.sdf): Bàn đáp chính `ID=0` (`plane 0.50×0.50 m`, đặt `z = 0.002 m` tránh Z-fighting, không gắn collision).
- [models/distractor_tag_id7/](./models/distractor_tag_id7/model.sdf): Tag nhiễu `ID=7` (`plane 0.40×0.40 m`).
- [models/iris_downward_cam/](./models/iris_downward_cam/model.sdf): Kế thừa `iris_with_ardupilot`, gắn cố định `downward_cam_link` ở `<pose degrees="true">0 0 -0.05 0 90 0</pose>` (nhìn thẳng xuống `-Z_b`, `800×600`, `HFOV = 1.57079632679`, `20 Hz`, topic `/downward_camera/image`).
- [worlds/precision_landing_world.sdf](./worlds/precision_landing_world.sdf): Đặt `aruco_landing_pad` tại `(0, 0, 0)`, `distractor_tag_id7` tại `(1.2, 1.2, 0)`, `iris_downward_cam` tại `(0, 0, 0.195, yaw=90°)` để mũi Drone hướng Bắc (`Yaw = 0°` NED).

### Bước 5 — Tạo các module C++ theo thứ tự phụ thuộc
1. [app/include/Types.h](./app/include/Types.h): Thêm `visionConfigPath`, `videoFilePath`, `saveSnapshotPath`, `headless`; mặc định `mode = "gazebo"`.
2. [app/include/MavlinkNode.h](./app/include/MavlinkNode.h) & [app/src/MavlinkNode.cpp](./app/src/MavlinkNode.cpp): Giao tiếp UDP MAVLink 2 & gửi `LANDING_TARGET` (`MAV_FRAME_BODY_FRD`).
3. [app/include/FrameTransformer.h](./app/include/FrameTransformer.h) & [app/src/FrameTransformer.cpp](./app/src/FrameTransformer.cpp):
   ```cpp
   // Camera gắn pitch=+90°: cạnh trên ảnh = +X_b (mũi), cạnh phải ảnh = +Y_b (phải), trục quang = +Z_b (xuống)
   out.xFwdM     = -camPose.yCamM + offsetXFrdM;
   out.yRightM   =  camPose.xCamM + offsetYFrdM;
   out.zDownM    =  camPose.zCamM + offsetZFrdM; // +0.05 m
   ```
4. [app/include/TagPoseEstimator.h](./app/include/TagPoseEstimator.h) & [app/src/TagPoseEstimator.cpp](./app/src/TagPoseEstimator.cpp): Đọc YAML, `detectMarkers` với **`cv::aruco::CORNER_REFINE_APRILTAG`**, `minMarkerPerimeterRate = 0.015`, lọc đúng `valid_tag_id = 0` (vẽ đỏ `IGNORED ID=...` cho tag sai), giải `cv::solvePnP(..., cv::SOLVEPNP_IPPE_SQUARE)` và vẽ HUD (`560×82 px`).
5. [app/include/ICameraSource.h](./app/include/ICameraSource.h) & [app/src/CameraSources.cpp](./app/src/CameraSources.cpp): Interface `ICameraSource` tách rời `VideoFileCamera` (đọc `.avi`/`.mp4`) và `GzTransportCamera` (subscribe `/downward_camera/image`, bảo vệ bằng `std::mutex` + bộ đếm sequence).
6. [app/include/PrecLandController.h](./app/include/PrecLandController.h) & [app/src/PrecLandController.cpp](./app/src/PrecLandController.cpp): FSM cho `video | gazebo`, chờ khóa EKF (`5.0 s` dự phòng), lưu ảnh overlay, xuất CSV 23 cột. *(Đã sửa `m_failsafeTimer` chỉ chạy sau khi `m_targetCutTriggered == true`.)*
7. [app/src/main.cpp](./app/src/main.cpp) & [app/tests/test_vision_pipeline.cpp](./app/tests/test_vision_pipeline.cpp) & [app/CMakeLists.txt](./app/CMakeLists.txt): Liên kết Qt + OpenCV 4 + `gz-transport13` + `gz-msgs10` + MAVLink v2.0 C.

### Bước 6 — Tạo script chạy & cấp quyền thực thi
- [scripts/run_week6_video_test.sh](./scripts/run_week6_video_test.sh): Build, tự sinh video nếu thiếu, chạy `--headless` / `--gui`.
- [scripts/run_full_gazebo_demo.sh](./scripts/run_full_gazebo_demo.sh): Tự khởi động `setsid gz sim` + `arducopter --model JSON` + `week6_precland_app`, dọn sạch tiến trình sau mỗi ca bằng kill process group; hỗ trợ `--smoke`, `--suite`, `pos1`, `pos2`, `pos3`, `lost`.
```bash
chmod +x /home/nxd/INTERN_TERM/week6/env.sh /home/nxd/INTERN_TERM/week6/scripts/*.sh
```

---

## 2. Cấu trúc & Chức năng từng Module

```text
week6/
├── README.md
├── env.sh                                # Xuất WEEK6_ROOT, GZ_SIM_SYSTEM_PLUGIN_PATH, GZ_SIM_RESOURCE_PATH
├── config/
│   ├── camera_and_tag.yaml               # Ma trận Pinhole (K, D), DICT_APRILTAG_36h11, ID=0, 0.40 m
│   └── sitl_plnd_gazebo.parm             # PLND_TYPE=1, PLND_STRICT=1, RNGFND1_TYPE=0, PLND_ALT_MIN/MAX=0
├── app/
│   ├── CMakeLists.txt                    # Qt + OpenCV 4 + gz-transport13 + gz-msgs10 + MAVLink
│   ├── include/ (Types, MavlinkNode, FrameTransformer, TagPoseEstimator, ICameraSource, PrecLandController)
│   ├── src/ (main.cpp, MavlinkNode.cpp, FrameTransformer.cpp, TagPoseEstimator.cpp, CameraSources.cpp, PrecLandController.cpp)
│   ├── tools/generate_precland_assets.cpp # Sinh texture id0/id7 & sample_apriltag_test.avi
│   └── tests/test_vision_pipeline.cpp    # CTest: VisionPipelineTest
├── models/
│   ├── aruco_landing_pad/                # Pad chính ID=0 (cạnh đen 0.400 m)
│   ├── distractor_tag_id7/               # Tag nhiễu ID=7
│   └── iris_downward_cam/                # Iris kèm camera hướng xuống 800x600 @ 20 Hz
├── worlds/precision_landing_world.sdf    # World Gazebo Sim 8 (CMAC coords)
├── data/sample_apriltag_test.avi         # Video mẫu 160 frame @ 20 FPS
├── scripts/
│   ├── run_week6_video_test.sh           # Kiểm thử offline OpenCV (Tuần 6A)
│   └── run_full_gazebo_demo.sh           # Nghiệm thu Gazebo Sim 8 (Tuần 6B)
└── logs/
    ├── week6_acceptance_summary.csv      # Kết quả 4 ca --suite + 1 ca GUI pos3
    ├── week6_smoke.csv                   # Kết quả smoke test sau khi tách thư mục
    ├── week6_video_overlay.png           # Ảnh debug trên video mẫu
    └── week6_gazebo_overlay.png          # Ảnh debug từ camera đáy thực Gazebo
```

---

## 3. Setup, Cách chạy & Kết quả

### Setup & Build + Unit Test
```bash
# Yêu cầu: Qt 5/6, OpenCV 4 (aruco, calib3d, videoio, highgui), Gazebo Sim 8, gz-transport13, gz-msgs10
source /home/nxd/INTERN_TERM/week6/env.sh
cmake -S /home/nxd/INTERN_TERM/week6/app -B /home/nxd/INTERN_TERM/week6/app/build
cmake --build /home/nxd/INTERN_TERM/week6/app/build -j$(nproc)
ctest --test-dir /home/nxd/INTERN_TERM/week6/app/build --output-on-failure
```

### Tuần 6A — Kiểm thử Video mẫu (`sample_apriltag_test.avi`)
```bash
/home/nxd/INTERN_TERM/week6/scripts/run_week6_video_test.sh --headless
/home/nxd/INTERN_TERM/week6/scripts/run_week6_video_test.sh --gui
```

### Tuần 6B — Nghiệm thu Gazebo Sim 8
```bash
# Trọn bộ 4 ca headless (3 vị trí lệch tâm + 1 ca mất tag):
/home/nxd/INTERN_TERM/week6/scripts/run_full_gazebo_demo.sh --suite

# Smoke test nhanh 1 ca headless (không ghi đè week6_acceptance_summary.csv):
/home/nxd/INTERN_TERM/week6/scripts/run_full_gazebo_demo.sh --smoke

# Chạy trực quan kèm Gazebo GUI & cửa sổ debug OpenCV (pos1 | pos2 | pos3 | lost):
/home/nxd/INTERN_TERM/week6/scripts/run_full_gazebo_demo.sh pos3
/home/nxd/INTERN_TERM/week6/scripts/run_full_gazebo_demo.sh lost
```

### Kết quả thực tế

- **`ctest`**: `VisionPipelineTest` — **1/1 PASS (`0.04 s`)**.
- **Tuần 6A — Video mẫu** ([logs/week6a_video_test.log](./logs/week6a_video_test.log)): **`160` frame** — **`100/100`** `ID=0`, **`60/60`** frame không hợp lệ được bỏ qua, **`70/70`** tag nhiễu `ID=7` bị loại bỏ.

![Kết quả kiểm thử video mẫu AprilTag 36h11](./logs/week6_video_overlay.png)

- **Tuần 6B — Nghiệm thu Gazebo Sim 8** (trích nguyên văn [logs/week6_acceptance_summary.csv](./logs/week6_acceptance_summary.csv)):

| `case_name` | `start (N, E, Alt)` | `outcome` | `e_xy (m)` | `Valid / Rej ID=7` | `retry_climb` | Trạng thái |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `week6_gz_pos1_se` | `(-1.80, 1.50, 5.0m)` | `LANDED_DISARMED` | **`0.000`** | `262 / 87` | `0.00 m` | **PASS** |
| `week6_gz_pos2_nw` | `(1.80, -1.60, 5.0m)` | `LANDED_DISARMED` | **`0.000`** | `267 / 94` | `0.00 m` | **PASS** |
| `week6_gz_pos3_ne_distractor` | `(1.60, 1.50, 5.0m)` | `LANDED_DISARMED` | **`0.000`** | `273 / 98` | `0.00 m` | **PASS** |
| `week6_gz_lost_tag` | `(-1.50, 1.00, 5.2m, Cut=3.2m)` | `HOVER_HOLD_VERY_STRICT`* | **`0.038`** | `107 / 36` | **`+3.51 m`** | **PASS** |
| `gui_pos3_ne_distractor` *(GUI)* | `(1.60, 1.50, 5.0m)` | `LANDED_DISARMED` | **`0.000`** | `258 / 97` | `0.00 m` | **PASS** |

*\*Ghi chú: Ở ca `week6_gz_lost_tag`, bản tin `PrecLand: Failsafe Measures` phát sớm 158 ms trước khi `Init Complete` khiến bộ đếm dừng sớm 11 s kích hoạt ngay đỉnh cú leo Retry `4.71 m` (`Vz = 0.17 m/s`). Hành vi `PLND_STRICT = 1` của ArduPilot vẫn thực thi đúng `CUT_TARGET (3.20 m) -> Target Lost (+2.0 s) -> Retrying (1.20 m -> 4.71 m)`. Lỗi khởi chạy `m_failsafeTimer` sớm đã được khắc phục trong [app/src/PrecLandController.cpp](./app/src/PrecLandController.cpp).*  
- **Smoke test sau khi tách** ([logs/week6_smoke.csv](./logs/week6_smoke.csv)): `week6_smoke_pos1_se`, `LANDED_DISARMED` (`42.6 s`), **`e_xy = 0.000 m`**, `ValidFrames = 267`, `RejectedWrongID = 83`.

![Ảnh debug camera đáy thực Gazebo Sim 8](./logs/week6_gazebo_overlay.png)

*(Ghi chú: Ảnh `week6_gazebo_overlay.png` chụp tại frame hợp lệ thứ 25 khi cả `ID=0` và `ID=7` đều nằm trong góc nhìn; trên toàn chuyến bay `pos3`, bộ lọc đã chủ động phát hiện và loại bỏ `98` lần tag nhiễu `ID=7`.)*

---

## 4. Troubleshooting — Các lỗi thực tế đã gặp & cách khắc phục

| Hiện tượng lỗi | Nguyên nhân | Cách khắc phục |
| :--- | :--- | :--- |
| Trên video mẫu, OpenCV C++ `4.5.4` bỏ sót **`38/100`** frame `ID=0` (trong khi Python OpenCV 5.0 bắt `100/100`) | `cv::aruco::CORNER_REFINE_SUBPIX` trên OpenCV `4.5.4` không dùng quad-segmentation chuyên biệt của AprilTag2. | Đổi sang **`cv::aruco::CORNER_REFINE_APRILTAG`** và `minMarkerPerimeterRate = 0.015` trong [TagPoseEstimator.cpp](./app/src/TagPoseEstimator.cpp) → đạt **`100/100`** `ID=0` và giữ **`70/70`** loại `ID=7`. |
| `Arm: Rangefinder 1: No Data` chặn `ARM` khi chạy Gazebo `--model JSON` | `ArduPilotPlugin` của `iris_with_ardupilot` không gửi trường `rng[]` trong gói JSON; `gazebo-iris.parm` mặc định lại bật `RNGFND1_TYPE 1`. | Nạp [sitl_plnd_gazebo.parm](./config/sitl_plnd_gazebo.parm) **sau** `gazebo-iris.parm` để đặt `RNGFND1_TYPE 0`, `PLND_ALT_MIN 0`, `PLND_ALT_MAX 0` (`AC_PrecLand` dùng trực tiếp `distance > 0` từ `solvePnP` và vẫn giữ `check_if_sensor_in_range() = true`). |
| Script bị treo mãi sau khi `week6_precland_app` thoát `0` | Launcher `gz sim` không tắt hết tiến trình con `gz sim server` khi nhận `SIGTERM`. | Khởi chạy bằng `setsid gz sim ...`, tắt cả process group (`kill -TERM/-KILL -- -"$GZ_PID"`) và dùng regex ngoặc vuông `[g]z sim` để không tự kill shell. |
| Tag `ID=0` nhấp nháy (`Target Found` / `Init Failed`) ở độ cao `7.0 m` | Với `HFOV = 90°`, `800×600`, cạnh đen `0.40 m` ở `7 m` chỉ rộng `~23 px` (`~2.8 px/cell`). | Hạ độ cao bắt đầu xuống **`5.0 m`** (`~32 px`, trường nhìn mặt đất `10 m × 7.5 m`; `5.2 m` / `Cut = 3.2 m` cho ca mất tag) giúp EKF khóa ổn định ngay. |
| Ca `week6_gz_lost_tag` ghi nhãn `HOVER_HOLD_VERY_STRICT` ngay khi leo tới đỉnh Retry `4.71 m` | `m_failsafeTimer` khởi chạy từ bản tin `Failsafe Measures` sớm trước khi `Init Complete` (lúc chưa cắt target). | Đã sửa trong [PrecLandController.cpp](./app/src/PrecLandController.cpp): chỉ gọi `m_failsafeTimer.start()` khi `m_targetCutTriggered == true`. |
| Sai số scale `1.3%` trong `VisionPipelineTest` lúc mới tạo | `warpPerspective` dùng `s = cols - 1` và mask số nguyên làm xén viền marker. | Dùng `s = static_cast<float>(markerBgr.cols)` và `cv::BORDER_TRANSPARENT` (không mask cứng) ở cả test và `generate_precland_assets.cpp`. |
