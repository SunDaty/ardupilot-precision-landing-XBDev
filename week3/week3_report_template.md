# Báo cáo Thực hành Tuần 3 — C++/Qt, CMake và MAVLink 2

**Họ và tên:** `<Điền tên của bạn>`  
**Ngày thực hiện:** `2026-11-26`  
**Môi trường:** Ubuntu 22.04 | `g++ 11.4.0` (C++17) | `CMake 3.22.1` | Qt Core & Qt Network (hỗ trợ Qt 6 & Qt 5) | MAVLink v2.0 C (`ardupilotmega/mavlink.h`) | ArduCopter SITL  
**Tài liệu tham chiếu:**
- [Getting started with CMake — Qt 6](https://doc.qt.io/qt-6/cmake-get-started.html)
- [QUdpSocket Class — Qt 6](https://doc.qt.io/qt-6/qudpsocket.html)
- [Heartbeat/Connection Protocol — MAVLink Guide](https://mavlink.io/en/services/heartbeat.html)
- [Copter Commands in Guided Mode — ArduPilot Dev](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)

---

## 1. Mục tiêu & Tiêu chí Nghiệm thu Tuần 3
- Cài đặt/chuẩn hóa môi trường Qt 6, Qt Creator, CMake và build dự án **từ terminal**.
- Viết ứng dụng console C++ sử dụng **`QUdpSocket`**, **`QTimer`** và thư viện **MAVLink C v2.0**.
- Giải thích rõ: `HEARTBEAT`, `System ID / Component ID`, `COMMAND_ACK`, Telemetry, `LOCAL_NED`, `type_mask` và cơ chế timeout setpoint (`GUID_TIMEOUT`).
- **Tiêu chí đạt**:
  1. App nhận `HEARTBEAT` và vị trí `LOCAL_POSITION_NED` từ SITL.
  2. Chuyển `GUIDED`, `arm`, `takeoff`, gửi `SET_POSITION_TARGET_LOCAL_NED` **dạng vị trí** và **dạng vận tốc**, rồi chuyển `LAND`.
  3. Ghi log đầy đủ **`COMMAND_ACK`** cho các lệnh có ACK, kiểm tra mode/arm qua **`HEARTBEAT`** và xác nhận tác dụng của setpoint qua telemetry.
  4. **Dừng luồng vận tốc** và kiểm chứng phản ứng phanh tự động của ArduCopter bằng log thực tế.

---

## 2. Cấu trúc Dự án C++/Qt & Lệnh Build từ Terminal

Thư mục dự án: `/home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/`
- [CMakeLists.txt](file:///home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/CMakeLists.txt): Cấu hình C++17, `CMAKE_AUTOMOC ON`, ưu tiên `Qt6::Core`/`Qt6::Network` (tự tương thích `Qt5` nếu máy chưa cài `qt6-base-dev`), include hệ thống MAVLink v2.0 C.
- [src/MavlinkOffboardApp.h](file:///home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/src/MavlinkOffboardApp.h) & [src/MavlinkOffboardApp.cpp](file:///home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/src/MavlinkOffboardApp.cpp): Máy trạng thái (Finite State Machine) bất đồng bộ dùng `QUdpSocket` (`readyRead`) và 3 `QTimer` (`1 Hz` Heartbeat, `10 Hz` Control/Setpoint, `2 Hz` Telemetry Log).
- [src/main.cpp](file:///home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/src/main.cpp): Entry point `QCoreApplication` + `QCommandLineParser`.
- [README.md](file:///home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/README.md) & [run_week3_demo.sh](file:///home/nxd/INTERN_TERM/week3/run_week3_demo.sh).

### Lệnh cài đặt Qt 6 & Build từ Terminal
```bash
# Cài Qt 6 & Qt Creator (nếu chưa cài trên Ubuntu 22.04)
sudo apt update && sudo apt install -y build-essential cmake qt6-base-dev qtcreator

# Build từ terminal
cd /home/nxd/INTERN_TERM/week3/qt_mavlink_offboard
cmake -S . -B build
cmake --build build -j$(nproc)
```

---

## 3. Kết quả Kiểm thử Thực tế trên SITL (`logs/qt_mavlink_sample.log`)

File log đầy đủ: **[logs/qt_mavlink_sample.log](file:///home/nxd/INTERN_TERM/week3/logs/qt_mavlink_sample.log)** (Tổng thời gian: **`89.1 giây`**, kết thúc mã `0`).

### 3.1. Xác nhận `COMMAND_ACK` & `HEARTBEAT`

| Thời điểm | Lệnh gửi đi (`COMMAND_LONG`) | `COMMAND_ACK` nhận được | Xác nhận qua `HEARTBEAT` / Telemetry |
| :---: | :--- | :--- | :--- |
| `22:37:42.849` | 4× `MAV_CMD_SET_MESSAGE_INTERVAL (511)` | 4× `MAV_RESULT_ACCEPTED (0)` từ `(sys=1, comp=1)` | Luồng `LOCAL_POSITION_NED`, `GPS_RAW_INT`, `EKF_STATUS_REPORT` cập nhật 10 Hz |
| `22:38:22.544` | `MAV_CMD_DO_SET_MODE (176)` → `GUIDED (4)` | `MAV_RESULT_ACCEPTED (0)` | `HEARTBEAT`: `STABILIZE (0) -> GUIDED (4)` |
| `22:38:22.744` | `MAV_CMD_COMPONENT_ARM_DISARM (400)` → `1` | `MAV_RESULT_ACCEPTED (0)` | `HEARTBEAT`: `armed=TRUE (ARMED)` |
| `22:38:22.944` | `MAV_CMD_NAV_TAKEOFF (22)` → `10.0 m` | `MAV_RESULT_ACCEPTED (0)` | `LOCAL_POSITION_NED`: `Alt` đạt `9.54 m` (và ổn định tại `10.00 m`) |
| `22:38:49.244` | `MAV_CMD_DO_SET_MODE (176)` → `LAND (9)` | `MAV_RESULT_ACCEPTED (0)` | `HEARTBEAT`: `GUIDED (4) -> LAND (9)`, chạm đất `0.00 m` và `armed=FALSE (DISARMED)` |

### 3.2. Xác nhận `SET_POSITION_TARGET_LOCAL_NED` Dạng Vị trí & Dạng Vận tốc

- **Chặng 5 — Setpoint Vị trí (`frame=LOCAL_NED (1)`, `type_mask=0x0DF8`)**:
  - Đích: `(X = 15.01 m, Y = -0.02 m, Z = -10.00 m)` (15 m về phía Bắc, độ cao 10 m).
  - Thực tế đo từ `LOCAL_POSITION_NED`: **`(X = 15.16 m, Y = 0.00 m, Alt = 9.99 m)`** → Sai số 3D = **`0.15 m <= 1.00 m`** (**ĐẠT**).
- **Chặng 6 — Setpoint Vận tốc (`frame=LOCAL_NED (1)`, `type_mask=0x0DC7`, phát `10 Hz` trong `5.0 s`)**:
  - Đích: `Vx = 0.0 m/s, Vy = +3.00 m/s, Vz = 0.0 m/s`.
  - Thực tế đo từ `LOCAL_POSITION_NED`: Copter tăng tốc mượt về phía Đông (`Vy`: `0.02 → 0.77 → 2.17 → 2.85 → 3.02 → 3.10 m/s`), tọa độ `Y` tịnh tiến từ `0.00 m` lên **`11.60 m`** trong khi độ cao giữ chặt `10.00 m` (**ĐẠT**).

### 3.3. Phản ứng khi Dừng luồng Vận tốc (Kiểm chứng `GUID_TIMEOUT = 3.0 s`)

Tại `22:38:42.144`, ứng dụng **ngừng hoàn toàn việc gửi `SET_POSITION_TARGET_LOCAL_NED`** (vận tốc tại thời điểm ngắt là `Vy = 3.10 m/s`) và tiếp tục ghi telemetry mỗi `0.5 s`:

| Thời gian sau khi ngắt (`t_stop`) | Tọa độ `Y` (East) | Vận tốc `Vy` (m/s) | Tốc độ ngang `SpeedXY` | Phân tích phản ứng của ArduCopter |
| :---: | :---: | :---: | :---: | :--- |
| `+0.30 s` | `12.52 m` | `3.10 m/s` | `3.10 m/s` | Còn trong cửa sổ `GUID_TIMEOUT (3.0 s)`, tiếp tục duy trì vận tốc cũ |
| `+1.80 s` | `17.13 m` | `3.05 m/s` | `3.05 m/s` | Tiếp tục bay theo lệnh vận tốc cuối cùng nhận được |
| `+2.80 s` | `20.17 m` | `3.01 m/s` | `3.01 m/s` | Sắp chạm ngưỡng timeout `3.0 s` |
| **`+3.30 s`** | `21.68 m` | **`2.98 m/s`** | `2.98 m/s` | **Hết `GUID_TIMEOUT (3.0 s)`**: ArduCopter bắt đầu kích hoạt giảm tốc an toàn |
| `+3.80 s` | `23.01 m` | `2.09 m/s` | `2.09 m/s` | Phanh hãm nhanh theo phương ngang |
| `+4.30 s` | `23.71 m` | `0.69 m/s` | `0.69 m/s` | Gần dừng hẳn |
| **`+4.70 s`** | `23.91 m` | **`0.18 m/s`** | **`0.18 m/s`** | **Xác nhận dừng hẳn**, sau đó đứng yên hover ổn định tại `Y = 24.02 m` (`SpeedXY = 0.04 m/s`) |

### 3.4. Hình ảnh Kết quả Mô phỏng Tuần 3 *(Chèn ảnh của bạn vào đây)*
- **Ảnh 3.1 — Kết quả Build CMake thành công từ Terminal**:
  > `[CHÈN ẢNH TẠI ĐÂY: Lưu vào week3/images/01_cmake_build.png]`
  <!-- ![Tuần 3 - Build CMake thành công](./images/01_cmake_build.png) -->
- **Ảnh 3.2 — Log nhận `COMMAND_ACK`, Setpoint Vị trí / Vận tốc và Phản ứng phanh sau `GUID_TIMEOUT`**:
  > `[CHÈN ẢNH TẠI ĐÂY: Lưu vào week3/images/02_ack_and_vel_stop_log.png]`
  <!-- ![Tuần 3 - ACK và dừng luồng vận tốc](./images/02_ack_and_vel_stop_log.png) -->
- **Ảnh 3.3 — Quỹ đạo bay thực tế trên MAVProxy Map / GCS**:
  > `[CHÈN ẢNH TẠI ĐÂY: Lưu vào week3/images/03_trajectory_map.png]`
  <!-- ![Tuần 3 - Quỹ đạo trên Map](./images/03_trajectory_map.png) -->

---

## 4. Danh mục Bàn giao & Tự đánh giá Tuần 3
- [x] **Tài liệu kiến thức Tuần 3**: [01_kien_thuc_tuan3.md](file:///home/nxd/INTERN_TERM/week3/01_kien_thuc_tuan3.md)
- [x] **Mã nguồn C++/Qt + CMake**: [qt_mavlink_offboard/](file:///home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/CMakeLists.txt) (build sạch từ terminal, `0 warnings, 0 errors`)
- [x] **Script chạy thử nghiệm**: [run_week3_demo.sh](file:///home/nxd/INTERN_TERM/week3/run_week3_demo.sh)
- [x] **Log kiểm thử thực tế**: [logs/qt_mavlink_sample.log](file:///home/nxd/INTERN_TERM/week3/logs/qt_mavlink_sample.log)

**Kết luận Tuần 3:** `[x] ĐẠT`
