# Tuần 2 — Điều khiển SITL Bay hình vuông bằng Python (`pymavlink`)

← Quay về [README.md gốc](../README.md) | Báo cáo chi tiết: [INTERN_REPORT.docx](../INTERN_REPORT.docx)

Tuần 2 chuyển từ thao tác gõ tay trên MAVProxy sang **lập trình tự động bằng Python (`pymavlink`)**: cấu hình file tham số SITL tái lập, tách riêng cổng UDP cho GCS và script điều khiển, bay quỹ đạo hình vuông `20 m × 20 m` theo hệ trục `LOCAL_NED` và kiểm tra xác nhận từ telemetry.

---

## 1. Thao tác từng bước tạo file (Blueprint theo thứ tự phụ thuộc)

### Bước 1 — Tạo thư mục & file cấu hình tham số [sitl_copter.parm](./sitl_copter.parm)
```bash
mkdir -p /home/nxd/INTERN_TERM/week2/logs
```
- **Mục đích**: Cố định các tham số bay để mọi lần chạy đều cho kết quả giống nhau (tái lập).
- **Điểm mấu chốt**:
  - `WPNAV_SPEED 500` (`5 m/s`), `WPNAV_SPEED_UP 250`, `WPNAV_SPEED_DN 150`.
  - `DISARM_DELAY 10`, `GUID_TIMEOUT 3.0` (bảo vệ an toàn khi mất lệnh vận tốc).
  - Bật GeoFence (`FENCE_ENABLE 1`, `FENCE_TYPE 3`, `FENCE_ALT_MAX 100`, `FENCE_RADIUS 150`).
  - Đặt tần số telemetry: `SR0_POSITION 10`, `SR0_EXTRA1 10`, `SR0_EXT_STAT 5` (tương tự cho `SR1`).

### Bước 2 — Tạo script khởi chạy SITL tách 2 cổng UDP [run_sitl_week2.sh](./run_sitl_week2.sh)
- **Mục đích**: Mở đồng thời **2 đầu ra UDP** để không tranh chấp cổng: `127.0.0.1:14550` cho GCS/MAVProxy và `127.0.0.1:14551` dành riêng cho Python.
- **Điểm mấu chốt**: Cố định tọa độ Home CMAC (`-35.363262,149.165237,584,353`), hỗ trợ 3 chế độ: mặc định (GUI), `--gazebo`, và `--headless` (chạy thẳng binary `arducopter` với `--serial0 udpclient:127.0.0.1:14551 --serial1 udpclient:127.0.0.1:14550`).

### Bước 3 — Tạo chương trình điều khiển chính [fly_square_mission.py](./fly_square_mission.py)
- **Mục đích**: Thực hiện tự động chu trình `WAIT_HEARTBEAT -> WAIT_EKF_GPS -> GUIDED -> ARM -> TAKEOFF -> 4 ĐỈNH HÌNH VUÔNG -> LAND -> DISARMED`, kèm watchdog `hb_timeout = 5.0 s` và `stage_timeout = 60.0 s`.
- **Điểm mấu chốt**: Gửi setpoint vị trí bằng `SET_POSITION_TARGET_LOCAL_NED`, **`type_mask = 0x0DF8`** (chỉ giữ vị trí `X, Y, Z`) và lưu ý **trục `Z` hướng xuống nên độ cao `10 m` phải truyền `z = -10.0`**.
  ```python
  # Hệ LOCAL_NED: +X = Bắc, +Y = Đông, +Z = Xuống (Down => độ cao alt là -alt)
  master.mav.set_position_target_local_ned_send(
      0, target_sys, target_comp,
      mavutil.mavlink.MAV_FRAME_LOCAL_NED,
      0x0DF8, x_north, y_east, -alt_m,
      0, 0, 0, 0, 0, 0, 0, 0
  )
  ```

### Bước 4 — Tạo bài tập tự thực hành tối giản [tutorial_pymavlink.py](./tutorial_pymavlink.py)
- **Mục đích**: Bản code tối giản để hiểu bản chất từng lệnh MAVLink cơ bản (`wait_heartbeat`, `set_mode`, `MAV_CMD_COMPONENT_ARM_DISARM`, `MAV_CMD_NAV_TAKEOFF`, `set_position_target_local_ned_send`, `motors_disarmed_wait`).

### Bước 5 — Tạo script chạy tự động 1 lệnh [run_week2_demo.sh](./run_week2_demo.sh) & cấp quyền
- **Mục đích**: Kiểm tra nếu SITL đang chạy sẵn thì chạy thẳng `fly_square_mission.py`; nếu chưa thì tự bật `run_sitl_week2.sh` ở nền, ghi stdout vào `logs/sitl_stdout.log` và dọn sạch tiến trình bằng `trap cleanup EXIT`.
```bash
chmod +x /home/nxd/INTERN_TERM/week2/run_sitl_week2.sh \
         /home/nxd/INTERN_TERM/week2/run_week2_demo.sh \
         /home/nxd/INTERN_TERM/week2/fly_square_mission.py
```

---

## 2. Cấu trúc & Chức năng từng Module

```text
week2/
├── README.md                 # Tài liệu Tuần 2
├── sitl_copter.parm          # File tham số ArduCopter SITL tái lập
├── run_sitl_week2.sh         # Khởi chạy SITL tách cổng 14550 (GCS) & 14551 (Python)
├── fly_square_mission.py     # Script chính bay hình vuông 20m×20m + watchdog lỗi
├── tutorial_pymavlink.py     # Bài tập tối giản tự thực hành pymavlink
├── run_week2_demo.sh         # Script tự động hóa 1 lệnh (buildless)
├── logs/
│   ├── flight_square_sample.log  # Log kết quả chuyến bay hình vuông mẫu
│   └── sitl_stdout.log           # Log đầu ra SITL khi chạy nền
└── sitl_run/                 # Thư mục runtime do ArduCopter SITL tạo (eeprom.bin, logs/*.BIN)
```

| File / Module | Chức năng chính |
| :--- | :--- |
| [sitl_copter.parm](./sitl_copter.parm) | Khóa thông số tốc độ, timeout, GeoFence và tần số phát telemetry. |
| [run_sitl_week2.sh](./run_sitl_week2.sh) | Wrapper SITL hỗ trợ GUI, `--headless`, `--gazebo`, tách cổng `14550` / `14551`. |
| [fly_square_mission.py](./fly_square_mission.py) | Điều khiển tuần tự có kiểm tra `COMMAND_ACK`, xác nhận `HEARTBEAT` / `LOCAL_POSITION_NED`, chống treo bằng timeout, tự xuất log vào `logs/`. |
| [tutorial_pymavlink.py](./tutorial_pymavlink.py) | Bài tập nhỏ minh họa luồng lệnh MAVLink cốt lõi (bay vuông `10 m × 10 m`, `Alt = 13 m`). |
| [run_week2_demo.sh](./run_week2_demo.sh) | Tự động phát hiện/khởi chạy SITL và dọn dẹp PID khi thoát. |

---

## 3. Setup, Cách chạy & Kết quả

### Setup
```bash
pip3 install --user pymavlink
```

### Cách chạy 1 — Tự động 1 lệnh
```bash
# Kèm giao diện MAVProxy (nếu có DISPLAY):
/home/nxd/INTERN_TERM/week2/run_week2_demo.sh

# Chế độ không GUI:
/home/nxd/INTERN_TERM/week2/run_week2_demo.sh --headless
```

### Cách chạy 2 — Mở 2 Terminal để quan sát quỹ đạo trên Map
- **Terminal 1 (SITL + MAVProxy Map)**:
  ```bash
  /home/nxd/INTERN_TERM/week2/run_sitl_week2.sh
  ```
- **Terminal 2 (Python)**:
  ```bash
  python3 /home/nxd/INTERN_TERM/week2/fly_square_mission.py --altitude 10 --side 20
  ```

### Kết quả thực tế (trích [logs/flight_square_sample.log](./logs/flight_square_sample.log))
- Cấu hình: `udpin:127.0.0.1:14551 | altitude=10.0m | side=20.0m | tolerance=1.00m`.
- Tổng thời gian: **`57.2 s`** | Chạm đất `SIM Hit ground at 0.499573 m/s`, `Alt = -0.00 m`, `DISARMED`.

| Chặng | Setpoint `(N, E, Alt)` | Thực tế `(N, E, Alt)` | Sai số 3D |
| :--- | :--- | :--- | :--- |
| Góc 1 (Bắc) | `(20.02, -0.02, 10.00 m)` | `(20.33, -0.04, 10.00 m)` | **`0.31 m`** |
| Góc 2 (Đông Bắc) | `(20.02, 19.98, 10.00 m)` | `(20.02, 20.25, 10.00 m)` | **`0.27 m`** |
| Góc 3 (Đông) | `(0.02, 19.98, 10.00 m)` | `(-0.22, 19.98, 10.00 m)` | **`0.24 m`** |
| Góc 4 (Home) | `(0.02, -0.02, 10.00 m)` | `(0.02, -0.26, 10.00 m)` | **`0.24 m`** |

---

## 4. Troubleshooting — Các lỗi thực tế đã gặp & cách khắc phục

| Hiện tượng lỗi | Nguyên nhân | Cách khắc phục |
| :--- | :--- | :--- |
| [tutorial_pymavlink.py](./tutorial_pymavlink.py) **treo vô hạn tại `master.motors_armed_wait()`** | Hàm này chờ `HEARTBEAT` mang cờ `ARMED` mà không có timeout; nếu lệnh ARM bị từ chối (do EKF chưa xong hoặc đụng cổng UDP `14550` với GCS) chương trình đứng yên mãi. | Dùng vòng lặp kiểm tra `COMMAND_ACK` có `timeout=2`, tách cổng `14551` riêng cho Python như [fly_square_mission.py](./fly_square_mission.py), và đợi EKF/GPS sẵn sàng trước khi ARM. |
| Copter bay chúi xuống hoặc không cất lên khi gửi `SET_POSITION_TARGET_LOCAL_NED` | Nhầm dấu trục `Z` dương thay vì âm trong hệ `LOCAL_NED`. | Luôn truyền `z = -abs(altitude)` (độ cao `10 m` → `z = -10.0`). |
| Gửi lệnh `TAKEOFF` không tác dụng sau khi `ARM` | Chờ quá `DISARM_DELAY = 10 s` khiến ArduCopter tự tắt động cơ trước khi `TAKEOFF` được gửi. | Gửi `MAV_CMD_NAV_TAKEOFF` ngay lập tức sau khi `HEARTBEAT` xác nhận `ARMED`. |
| Python không nhận được gói nào từ SITL | `udpin:127.0.0.1:14550` bị MAVProxy/GCS chiếm trước hoặc chưa truyền `--out=udp:127.0.0.1:14551`. | Dùng [run_sitl_week2.sh](./run_sitl_week2.sh) đã cấu hình sẵn `14550` (GCS) và `14551` (Python). |
