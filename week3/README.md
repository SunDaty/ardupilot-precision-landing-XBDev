# Tuần 3 — Ứng dụng Console C++/Qt + CMake & MAVLink 2

← Quay về [README.md gốc](../README.md) | Báo cáo chi tiết: [INTERN_REPORT.docx](../INTERN_REPORT.docx)

Tuần 3 chuyển từ Python sang kiến trúc **C++17 / Qt (`QUdpSocket`, `QTimer`) + CMake + MAVLink v2.0 C** theo mô hình **hướng sự kiện không chặn (Event-Driven Non-Blocking)** — nền tảng trực tiếp cho các ứng dụng Tuần 5 và Tuần 6.

---

## 1. Thao tác từng bước tạo file (Blueprint theo thứ tự phụ thuộc)

### Bước 1 — Tạo cấu trúc thư mục dự án chính
```bash
mkdir -p /home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/src
mkdir -p /home/nxd/INTERN_TERM/week3/logs
```

### Bước 2 — Tạo lớp lõi [MavlinkOffboardApp.h](./qt_mavlink_offboard/src/MavlinkOffboardApp.h) & [MavlinkOffboardApp.cpp](./qt_mavlink_offboard/src/MavlinkOffboardApp.cpp)
- **Mục đích**: Đóng gói toàn bộ logic UDP socket, giải mã gói MAVLink v2.0 C, state machine 10 chặng (`WAIT_HEARTBEAT` → `WAIT_EKF` → `GUIDED` → `ARM` → `TAKEOFF` → `POS_SETPOINT` → `VEL_STREAM` → `OBSERVE_STOP` → `LAND` → `DONE`) và ghi log.
- **Điểm mấu chốt bắt buộc phải có**:
  1. Khai báo macro `Q_OBJECT` trong `.h` để sử dụng Signal/Slot của Qt.
  2. Dùng `QUdpSocket::readyRead` để nhận gói tin bất đồng bộ và `QTimer` (`100 ms` = `10 Hz`) thay cho `sleep()` / `while(true)` chặn luồng.
  3. **Lọc `HEARTBEAT` của Autopilot**: bỏ qua `HEARTBEAT` phát từ GCS/MAVProxy (`hb.type == MAV_TYPE_GCS`).
  4. Dùng `type_mask = 0x0DF8` cho setpoint **Vị trí** (`+15 m` Bắc) và **`type_mask = 0x0DC7`** cho luồng setpoint **Vận tốc** (`Vy = +3.0 m/s` phát đều `10 Hz` trong `5.0 s`).
  5. Ngừng phát luồng vận tốc trong `7.0 s` để kiểm chứng cơ chế an toàn **`GUID_TIMEOUT = 3.0 s`**.

### Bước 3 — Tạo điểm vào chương trình [main.cpp](./qt_mavlink_offboard/src/main.cpp)
- **Mục đích**: Khởi tạo `QCoreApplication`, đọc tham số dòng lệnh qua `QCommandLineParser` (`--port`, `--alt`, `--pos-north`, `--vel-east`, `--vel-duration`, `--stop-observe`), khởi chạy `MavlinkOffboardApp` và vào vòng lặp sự kiện `app.exec()`.

### Bước 4 — Tạo file cấu hình build [CMakeLists.txt](./qt_mavlink_offboard/CMakeLists.txt)
- **Mục đích**: Cấu hình chuẩn C++17, bật `CMAKE_AUTOMOC ON` cho `Q_OBJECT`, liên kết Qt (`Core`, `Network`) và header-only MAVLink v2.0 C từ cây build ArduPilot.
- **Đoạn mã trọng tâm**:
  ```cmake
  set(CMAKE_AUTOMOC ON)
  find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Network)
  find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Network)

  set(MAVLINK_INCLUDE_DIR "$ENV{HOME}/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0"
      CACHE PATH "Đường dẫn tới thư mục header MAVLink v2.0 C")
  target_include_directories(qt_mavlink_offboard SYSTEM PRIVATE "${MAVLINK_INCLUDE_DIR}")
  target_compile_options(qt_mavlink_offboard PRIVATE -Wall -Wextra -Wno-address-of-packed-member)
  ```

### Bước 5 — Tạo script tự động build & chạy [run_week3_demo.sh](./run_week3_demo.sh)
- **Mục đích**: Tự động chạy `cmake -S ... -B build && cmake --build`, kiểm tra xem SITL đã chạy chưa (nếu chưa thì gọi lại `../week2/run_sitl_week2.sh`) rồi chạy `qt_mavlink_offboard`, có `trap cleanup EXIT` dọn tiến trình SITL.
```bash
chmod +x /home/nxd/INTERN_TERM/week3/run_week3_demo.sh
```

---

## 2. Cấu trúc & Chức năng từng Module

```text
week3/
├── README.md                    # Tài liệu Tuần 3 (bạn đang đọc)
├── 01_kien_thuc_tuan3.md        # Tài liệu giải thích sâu CMake, Qt, Signal/Slot, QTimer
├── week3_report_template.md     # Mẫu báo cáo Tuần 3
├── run_week3_demo.sh            # Script 1 lệnh: build CMake + mở SITL + chạy app
├── qt_mavlink_offboard/         # Dự án chính C++/Qt + MAVLink 2
│   ├── CMakeLists.txt           # Cấu hình build CMake (ưu tiên Qt 6, tương thích Qt 5)
│   ├── README.md                # Ghi chú nhanh riêng của module qt_mavlink_offboard
│   └── src/
│       ├── main.cpp             # QCoreApplication & parse CLI flags
│       ├── MavlinkOffboardApp.h # Khai báo class, Signal/Slot, trạng thái FSM
│       └── MavlinkOffboardApp.cpp # Logic UDP, MAVLink encode/decode, 10 chặng bay
├── task1/                       # Bài tập nhỏ làm quen CMake
├── mini_qt_mavlink/             # Bài tập nhỏ làm quen Qt + MAVLink
└── logs/
    ├── qt_mavlink_sample.log    # Log kết quả kiểm chứng mẫu
    └── sitl_stdout.log          # Log stdout SITL nền
```

| Module / Tài liệu liên quan | Chức năng |
| :--- | :--- |
| [qt_mavlink_offboard/](./qt_mavlink_offboard/) | Ứng dụng C++/Qt chính điều khiển Position, Velocity (`10 Hz`), kiểm chứng `GUID_TIMEOUT` và `LAND`. |
| [01_kien_thuc_tuan3.md](./01_kien_thuc_tuan3.md) | Giải thích bản chất CMake, Qt Event Loop, `QUdpSocket`, `QTimer` và bài tập nhỏ. |
| [task1/](./task1/) & [mini_qt_mavlink/](./mini_qt_mavlink/) | Các bài tập khởi động nhỏ được giữ nguyên để tham khảo/ôn tập. |
| [qt_mavlink_offboard/README.md](./qt_mavlink_offboard/README.md) & [week3_report_template.md](./week3_report_template.md) | Hướng dẫn ngắn riêng của app và mẫu báo cáo Tuần 3. |

---

## 3. Setup, Cách chạy & Kết quả

### Setup
```bash
sudo apt update && sudo apt install -y build-essential cmake qt6-base-dev qtcreator
# (Nếu hệ thống dùng Qt 5: qtbase5-dev — CMake tự động nhận diện)
```

### Build thủ công từ terminal
```bash
cd /home/nxd/INTERN_TERM/week3/qt_mavlink_offboard
cmake -S . -B build && cmake --build build -j$(nproc)
```

### Cách chạy 1 — Tự động 1 lệnh
```bash
/home/nxd/INTERN_TERM/week3/run_week3_demo.sh
# Hoặc không mở GUI:
/home/nxd/INTERN_TERM/week3/run_week3_demo.sh --headless
```

### Cách chạy 2 — Mở 2 Terminal
- **Terminal 1 (SITL + MAVProxy Map)**:
  ```bash
  /home/nxd/INTERN_TERM/week2/run_sitl_week2.sh
  ```
- **Terminal 2 (App C++/Qt)**:
  ```bash
  /home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/build/qt_mavlink_offboard \
      --port 14551 --alt 10 --pos-north 15 --vel-east 3 --vel-duration 5 --stop-observe 7
  ```

### Kết quả thực tế (trích [logs/qt_mavlink_sample.log](./logs/qt_mavlink_sample.log), Qt `5.15.3`)

| Chặng | Mục tiêu kiểm chứng | Kết quả đo được |
| :--- | :--- | :--- |
| Chặng 0–4 | Kết nối Autopilot, EKF3, `GUIDED`, `ARM`, `TAKEOFF 10 m` | `COMMAND_ACK = ACCEPTED`, `Alt = 9.58 m` |
| Chặng 5 (Position `0x0DF8`) | Bay `+15.0 m` Bắc | `X = 15.15 m, Y = -0.00 m, Alt = 9.99 m` (sai số 3D **`0.14 m <= 1.00 m`**) |
| Chặng 6 (Velocity `0x0DC7`) | Luồng `Vy = +3.0 m/s` (`10 Hz`, `5.0 s`) | Đỉnh **`Vy = 3.11 m/s`**, vị trí `Y = 11.22 m` |
| Chặng 7 (Dừng luồng) | Quan sát `GUID_TIMEOUT = 3.0 s` trong `7.0 s` | Tại **`t = +4.70 s`**, tự phanh về **`SpeedXY = 0.17 m/s`** (`0.04–0.06 m/s` khi ổn định) |
| Chặng 8–9 (`LAND`) | Chuyển `LAND` và hạ cánh | `SIM Hit ground at 0.500247 m/s`, `Alt = -0.04 m` |

---

## 4. Troubleshooting — Các lỗi thực tế đã gặp & cách khắc phục

| Hiện tượng lỗi | Nguyên nhân | Cách khắc phục |
| :--- | :--- | :--- |
| Hàng loạt cảnh báo `-Waddress-of-packed-member` khi biên dịch | Header MAVLink v2.0 C sinh tự động dùng struct packed. | Dùng `SYSTEM PRIVATE` trong `target_include_directories` và thêm `-Wno-address-of-packed-member`. |
| Lỗi linker `undefined reference to vtable for MavlinkOffboardApp` | Quên bật MOC của Qt khi class có `Q_OBJECT`. | Bật `set(CMAKE_AUTOMOC ON)` trong [CMakeLists.txt](./qt_mavlink_offboard/CMakeLists.txt). |
| App nhận nhầm `sysid/compid` của MAVProxy thay vì ArduCopter | `HEARTBEAT` của GCS cũng được broadcast trên UDP. | Lọc bỏ bản tin có `type == MAV_TYPE_GCS` trước khi khóa mục tiêu Autopilot. |
| Drone khựng lại giữa chừng khi đang test Velocity | Chỉ gửi setpoint vận tốc 1 lần nên sau `GUID_TIMEOUT = 3.0 s` ArduCopter tự phanh. | Dùng `QTimer` phát đều ở `10 Hz` trong suốt `vel-duration` (`5.0 s`). |
| `CMD_410 -> MAV_RESULT_FAILED` lúc chờ EKF | `REQUEST_MESSAGE` cho thông tin chưa sẵn sàng lúc SITL vừa khởi động. | Hiện tượng bình thường khi EKF chưa xong; đợi `ekf_horiz=true` và `local_ned=true` rồi mới gửi lệnh bay. |
