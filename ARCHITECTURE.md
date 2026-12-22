# Kiến trúc Hệ thống — ArduPilot Precision Landing (XB Dev)

← Quay về [README.md](./README.md)

Tài liệu này mô tả kiến trúc tổng thể, luồng dữ liệu thời gian thực, mô hình phân tầng module, các phép biến đổi hệ tọa độ 3D, máy trạng thái (FSM) và bản đồ cổng giao tiếp của toàn bộ lộ trình 6 tuần từ **ArduCopter SITL** đến **Hạ cánh Chính xác (Precision Landing)** tích hợp **OpenCV AprilTag** & **Gazebo Sim 8**.

---

## 1. Tổng quan Tiến hóa Kiến trúc qua 6 Tuần

Hệ thống tiến hóa qua 4 mô hình điều khiển rõ rệt, mỗi tuần tách thành một thư mục độc lập (`week1/` → `week6/`):

| Giai đoạn | Mô hình kiến trúc | Đặc trưng kỹ thuật chính |
| :--- | :--- | :--- |
| **Tuần 1** | GCS Thủ công (`MAVProxy ↔ SITL`) | Vận hành `sim_vehicle.py`, kiểm chứng Flight Modes, `Pre-Arm`, `EKF3` và tùy chọn cầu nối JSON Gazebo. |
| **Tuần 2** | Companion Tuần tự Blocking (`Python pymavlink`) | Gửi setpoint `LOCAL_NED` theo vòng lặp tuần tự, tách cổng `14550/14551`, có timeout & watchdog `HEARTBEAT`. |
| **Tuần 3** | Companion Event-Driven Non-Blocking (`C++17 / Qt`) | `QUdpSocket::readyRead` + 3 `QTimer` trên `QCoreApplication::exec()`, đóng gói MAVLink v2.0 C header-only, kiểm chứng `GUID_TIMEOUT`. |
| **Tuần 4** | Onboard Sandbox (`ArduPilot Lua Scripting`) | Logic bay chạy trực tiếp trong ArduCopter (callback `2 Hz`, không qua UDP/MAVLink); app Qt `qt_lua_monitor` chỉ lắng nghe thụ động. |
| **Tuần 5** | Closed-Loop Synthetic Precision Landing (`Qt + MAVLink`) | Tách 3 tầng module (`MavlinkNode`, `SyntheticTargetGen`, `PrecLandController`), thuần Qt (**0 phụ thuộc OpenCV/Gazebo**), kiểm chứng `BODY_FRD` & `PLND_STRICT = 0,1,2`. |
| **Tuần 6** | Closed-Loop Vision Precision Landing (`OpenCV + Gazebo Sim 8`) | Thay nguồn toán học bằng camera đáy Ogre2 thực qua `ICameraSource`, nhận diện `DICT_APRILTAG_36h11`, lọc tag nhiễu `ID=7`, `SOLVEPNP_IPPE_SQUARE`. |

---

## 2. Luồng Dữ liệu Thời gian thực (End-to-End Pipeline Tuần 6)

```mermaid
flowchart LR
    subgraph GZ["Gazebo Sim 8 (Ogre2 & Physics)"]
        WORLD["precision_landing_world.sdf\nPad ID=0 (0.40m) | Distractor ID=7"]
        CAM["downward_camera\n800x600 R8G8B8 @ 20 Hz"]
        PLUGIN["ArduPilotPlugin\n(UDP 9002/9003)"]
    end

    subgraph APP["week6_precland_app (C++17 / Qt / OpenCV)"]
        SRC["GzTransportCamera\n(ICameraSource + mutex\nlatest-frame-wins)"]
        EST["TagPoseEstimator\nAPRILTAG_36h11 | lọc ID=0\nsolvePnP IPPE_SQUARE"]
        TF["FrameTransformer\nCamera Optical -> BODY_FRD\n(+0.05m offset Z)"]
        FSM["PrecLandController\n(FSM 20 Hz + Log 2 Hz)"]
        MAV["MavlinkNode\n(QUdpSocket + MAVLink v2.0 C)"]
    end

    subgraph AP["ArduCopter SITL (--model JSON)"]
        PLND["AC_PrecLand\n(PLND_TYPE=1, PLND_STRICT=1)"]
        CTRL["EKF3 & Position/Land Controller"]
    end

    WORLD --> CAM
    CAM -- "gz::msgs::Image\n(Protobuf / ZeroMQ, 1.44 MB/frame)" --> SRC
    SRC -- "cv::Mat (BGR)" --> EST
    EST -- "PoseCam (x_c, y_c, z_c)" --> TF
    TF -- "TargetBodyFRD (Xf, Yr, Zd, dist)" --> FSM
    FSM --> MAV
    MAV -- "LANDING_TARGET #149\n(UDP 14551, 20 Hz, 60 B)" --> PLND
    PLND --> CTRL
    CTRL -- "PWM struct (rotor_0..3)" --> PLUGIN
    PLUGIN -- "JSON (IMU, Pos, Quat, Vel)" --> CTRL
```

*Ghi chú thiết kế*: Ở chế độ offline (`--mode video`), chỉ cần thay `GzTransportCamera` bằng `VideoFileCamera` qua cùng interface `ICameraSource` — toàn bộ tầng thị giác (`TagPoseEstimator`), biến đổi trục (`FrameTransformer`) và điều phối giữ nguyên không sửa đổi.

---

## 3. Kiến trúc Module & Tách biệt Phụ thuộc (`week5/` vs `week6/`)

Thay vì gộp chung socket, parser và state machine như `MavlinkOffboardApp` ở Tuần 3, `week5/` và `week6/` đều tách lớp rõ ràng qua thư viện tĩnh (`libweek5_precland_core.a` / `libweek6_precland_core.a`):

| Tầng | Module | Có ở `week5/` | Có ở `week6/` | Vai trò & Thiết kế |
| :--- | :--- | :---: | :---: | :--- |
| **Data Contracts** | `Types.h` | Có | Có | Định nghĩa `TargetBodyFRD`, `VehicleTelemetry`, `RunConfig`, hằng Flight Mode (`kModeGuided=4`, `kModeLand=9`). |
| **Communication** | `MavlinkNode` | Có | Có | Độc lập với FSM; bao gói `QUdpSocket`, `mavlink_parse_char()`, đóng gói `COMMAND_LONG`, `PARAM_SET`, `SET_POSITION_TARGET_LOCAL_NED`, `LANDING_TARGET #149`, và phát **6 Qt Signals** lên trên. |
| **Target (Math)** | `SyntheticTargetGen` | Có | — | Hàm thuần stateless tính `R_bn^T * (Pad - Drone)` phục vụ kiểm thử logic không cần mô phỏng hình ảnh. |
| **Perception** | `ICameraSource` + `CameraSources` | — | Có | Trừu tượng hóa nguồn ảnh (`VideoFileCamera` / `GzTransportCamera`). |
| **Perception** | `TagPoseEstimator` | — | Có | Nạp YAML `(K, D)`, `detectMarkers` với `CORNER_REFINE_APRILTAG`, lọc sai ID, `cv::solvePnP(..., SOLVEPNP_IPPE_SQUARE)`, vẽ HUD debug. |
| **Transform** | `FrameTransformer` | — | Có | Biến đổi tọa độ `Camera Optical → MAV_FRAME_BODY_FRD` và bù offset camera. |
| **Orchestration** | `PrecLandController` | Có | Có | Máy trạng thái chuyến bay, theo dõi `STATUSTEXT` của `AC_PrecLand`, cắt luồng target kiểm chứng `PLND_STRICT`, xuất CSV. |
| **Unit Tests** | `tests/test_*.cpp` | Có | Có | Kiểm thử độc lập bằng `ctest` trước khi bay SITL/Gazebo. |

**Lý do tách hoàn toàn `week5/` và `week6/`**: `week5/app/CMakeLists.txt` chỉ tìm `Qt Core/Network` và header MAVLink v2.0 C, giúp biên dịch và kiểm chứng thuật toán `BODY_FRD` / `PLND_STRICT` trên máy nhẹ không cần cài OpenCV hay Gazebo Sim 8.

---

## 4. Hệ trục Tọa độ & Mô hình Toán học

### 4.1. Bốn hệ trục tọa độ trong dự án

| Hệ trục | `+X` | `+Y` | `+Z` | Nơi sử dụng |
| :--- | :--- | :--- | :--- | :--- |
| **`LOCAL_NED` (Frame 1)** | Bắc (North) | Đông (East) | Xuống (Down, `Alt = -z`) | `LOCAL_POSITION_NED #32`, `SET_POSITION_TARGET_LOCAL_NED #84`, Lua `set_target_pos_NED` |
| **`MAV_FRAME_BODY_FRD` (Frame 12)** | Trước mũi (Forward) | Cánh phải (Right) | Dưới bụng (Down) | `LANDING_TARGET #149` (bắt buộc bởi `AC_PrecLand_MAVLink.cpp`) |
| **OpenCV Camera Optical** | Phải khung ảnh | Dưới khung ảnh | Ra khỏi ống kính | Đầu ra `tvec` của `cv::solvePnP` |
| **Gazebo World / FLU `base_link`** | Đông / Mũi | Bắc / Trái | Lên trên | `precision_landing_world.sdf`, `iris_downward_cam/model.sdf` |

*Đồng bộ hướng mũi Gazebo → NED*: `iris_with_ardupilot` sử dụng `<gazeboXYZToNED>0 0 0 180 0 90</gazeboXYZToNED>`, nên trong `precision_landing_world.sdf` drone được spawn với `<pose degrees="true">0 0 0.195 0 0 90</pose>` để mũi hướng chính Bắc (`Yaw = 0°` NED).

### 4.2. Các phép biến đổi cốt lõi

1. **`LOCAL_NED → BODY_FRD`** (`week5/app/src/SyntheticTargetGen.cpp`):
   $$R_{bn} = R_z(\psi) R_y(\theta) R_x(\phi), \qquad \mathbf{v}_{\text{FRD}} = R_{bn}^{T} (\mathbf{p}_{\text{pad,NED}} - \mathbf{p}_{\text{drone,NED}})$$
2. **Mô hình Camera Pinhole** (`week6/config/camera_and_tag.yaml`, `800×600`, `HFOV = 90°`, `D = 0`):
   $$f_x = f_y = \frac{W / 2}{\tan(\text{HFOV}/2)} = 400.0\text{ px}, \quad c_x = 400.0\text{ px}, \quad c_y = 300.0\text{ px}$$
3. **Thứ tự 4 đỉnh 3D cho `cv::SOLVEPNP_IPPE_SQUARE`** (`h = L/2 = 0.20 m`):
   `[-h, +h, 0]` (TL) → `[+h, +h, 0]` (TR) → `[+h, -h, 0]` (BR) → `[-h, -h, 0]` (BL).
4. **`Camera Optical → BODY_FRD`** (`week6/app/src/FrameTransformer.cpp`, camera gắn `pitch = +90°`, `z_offset = +0.05 m`):
   $$X_{\text{FRD}} = -y_c + \text{off}_x, \qquad Y_{\text{FRD}} = +x_c + \text{off}_y, \qquad Z_{\text{FRD}} = +z_c + 0.05, \qquad d = \|\mathbf{v}_{\text{FRD}}\| > 0$$

---

## 5. Máy trạng thái (FSM), An toàn & Quản lý Tiến trình

### 5.1. FSM điều khiển chuyến bay (`PrecLandController`)

```mermaid
stateDiagram-v2
    [*] --> WAIT_HEARTBEAT
    WAIT_HEARTBEAT --> WAIT_EKF_AND_PARAMS: Autopilot HEARTBEAT
    WAIT_EKF_AND_PARAMS --> SET_MODE_GUIDED: GPS>=3D & EKF & Param & CamReady
    SET_MODE_GUIDED --> ARM_MOTORS: HEARTBEAT mode=GUIDED
    ARM_MOTORS --> TAKEOFF: HEARTBEAT armed=true
    TAKEOFF --> FLY_TO_START_OFFSET: Alt >= target - 0.5m
    FLY_TO_START_OFFSET --> PRE_LAND_TARGET_LOCK: dist3d<=0.4m & speed<=0.3m/s
    PRE_LAND_TARGET_LOCK --> SET_MODE_LAND: Init Complete (hoặc timeout 5s)
    SET_MODE_LAND --> LAND_TRACKING: HEARTBEAT mode=LAND
    LAND_TRACKING --> DONE: Disarmed & Alt<=0.5m (hoặc Hover PLND_STRICT=2)
    DONE --> [*]
```

### 5.2. Cơ chế an toàn tích hợp
- **Heartbeat & Stage Watchdog**: Mất `HEARTBEAT > 5.0 s` hoặc kẹt 1 chặng quá `stageTimeoutSec` → thoát có mã lỗi rõ ràng.
- **`GUID_TIMEOUT` (Tuần 3)**: Tự phanh hãm khi ngừng phát luồng vận tốc `0x0DC7` quá `3.0 s`.
- **`PLND_STRICT = 0, 1, 2` (Tuần 5–6)**: Kiểm soát phản ứng của `AC_PrecLand` khi mất tag (`0`: hạ thẳng; `1`: leo cao Retry + failsafe rồi hạ; `2`: leo cao Retry rồi hover giữ chỗ).
- **Quản lý đa luồng Camera (Tuần 6)**: `GzTransportCamera::onImage()` chạy trên luồng mạng nội bộ `gz-transport`, bảo vệ buffer bằng `std::mutex` + bộ đếm `m_latestSeq` (**latest-frame-wins**) để Qt Event Loop (`20 Hz`) không xử lý ảnh cũ hay dồn hàng đợi trễ.
- **Tắt sạch mô phỏng Gazebo (Tuần 6)**: `run_full_gazebo_demo.sh` khởi chạy `setsid gz sim`, khi kết thúc gửi `TERM`/`KILL` theo process group (`-- -"$GZ_PID"`) và dọn dẹp bằng regex `[g]z sim` để không treo `gz sim server` và không tự kill shell.

---

## 6. Cấu trúc Thư mục Công khai & Bản đồ Cổng Truyền thông

```text
ardupilot-precision-landing-XBDev/
├── README.md                 # Tổng quan, hướng dẫn chạy, kết quả thực nghiệm & ảnh minh họa
├── ARCHITECTURE.md           # Tài liệu kiến trúc hệ thống (file này)
├── img/                      # Ảnh kết quả chạy thực tế các tuần (week1, week2, week4)
├── week1/                    # run_sitl.sh
├── week2/                    # sitl_copter.parm, run_sitl_week2.sh, fly_square_mission.py, tutorial_pymavlink.py, logs/
├── week3/                    # qt_mavlink_offboard/, task1/, mini_qt_mavlink/, run_week3_demo.sh, logs/
├── week4/                    # scripts/xb_guided_demo.lua, qt_lua_monitor/, sitl_lua*.parm, run_*.sh, logs/
├── week5/                    # env.sh, config/, app/ (thuần Qt+MAVLink), scripts/, logs/
└── week6/                    # env.sh, config/, app/ (Vision+Gazebo), models/, worlds/, data/, scripts/, logs/
```

| Giao thức / Kênh | Địa chỉ / Topic | Chiều truyền | Vai trò |
| :--- | :--- | :--- | :--- |
| MAVLink v2.0 (UDP) | `127.0.0.1:14550` | `SITL ↔ MAVProxy/GCS` | Quan sát Map/Console, gửi lệnh thủ công |
| MAVLink v2.0 (UDP) | `127.0.0.1:14551` | `SITL ↔ Python / C++ App` | Kênh điều khiển offboard, telemetry, `LANDING_TARGET #149` |
| MAVLink v2.0 (UDP) | `127.0.0.1:14561..14591` | `SITL -I1..I4 ↔ week5 --suite` | Chạy song song 4 ca kiểm thử độc lập không đụng cổng |
| Gazebo JSON / PWM (UDP) | `127.0.0.1:9002 / 9003` | `ArduPilotPlugin ↔ SITL --model JSON` | Trao đổi cảm biến (IMU, Pos, Quat, Vel) và lệnh PWM motor |
| Gazebo Transport (ZeroMQ) | `/downward_camera/image` | `Gazebo Ogre2 → week6_precland_app` | Luồng ảnh thô `800×600 R8G8B8 @ 20 Hz` (`~27.5 MB/s` IPC) |
