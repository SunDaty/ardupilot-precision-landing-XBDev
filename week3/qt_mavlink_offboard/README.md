# `qt_mavlink_offboard` — Ứng dụng Console C++/Qt điều khiển ArduCopter SITL (Tuần 3)

Ứng dụng console C++17 sử dụng **Qt Core & Qt Network (`QUdpSocket`, `QTimer`)** và thư viện **MAVLink v2.0 C** để giao tiếp và điều khiển ArduCopter SITL trong chế độ `GUIDED`.

## 1. Yêu cầu môi trường
- `cmake >= 3.16`, `g++` hỗ trợ C++17
- **Qt 6** (`qt6-base-dev` + `qtcreator`) — *tương thích ngược với Qt 5 (`qtbase5-dev`) nếu máy chưa cài Qt 6*:
  ```bash
  sudo apt update && sudo apt install -y build-essential cmake qt6-base-dev qtcreator
  ```
- Header MAVLink v2.0 C (mặc định tự nhận từ `$HOME/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0`).

## 2. Build từ Terminal
```bash
cd /home/nxd/INTERN_TERM/week3/qt_mavlink_offboard
cmake -S . -B build
cmake --build build -j$(nproc)
```
*(Nếu header MAVLink nằm ở thư mục khác, thêm `-DMAVLINK_INCLUDE_DIR=/path/to/mavlink/v2.0`).*

## 3. Chạy thử nghiệm với SITL

### Cách 1: Chạy 1 lệnh tự động (build + mở SITL nền + chạy app)
```bash
/home/nxd/INTERN_TERM/week3/run_week3_demo.sh
# Hoặc chế độ không GUI:
/home/nxd/INTERN_TERM/week3/run_week3_demo.sh --headless
```

### Cách 2: Mở SITL + MAVProxy Map/Console riêng rồi chạy binary
- **Terminal 1 (SITL)**:
  ```bash
  /home/nxd/INTERN_TERM/week2/run_sitl_week2.sh
  ```
- **Terminal 2 (App C++/Qt)**:
  ```bash
  /home/nxd/INTERN_TERM/week3/qt_mavlink_offboard/build/qt_mavlink_offboard \
      --port 14551 --alt 10 --pos-north 15 --vel-east 3 --vel-duration 5 --stop-observe 7
  ```

## 4. Kịch bản kiểm chứng bên trong ứng dụng
1. Nhận `HEARTBEAT` từ Autopilot (lọc bỏ GCS), ghi nhận `(sysid, compid)` và cấu hình luồng telemetry 10 Hz (`MAV_CMD_SET_MESSAGE_INTERVAL`, ghi `COMMAND_ACK`).
2. Chờ GPS 3D Fix và EKF3 khởi tạo `LOCAL_POSITION_NED`.
3. Chuyển mode `GUIDED` (`MAV_CMD_DO_SET_MODE`), `Arm` (`MAV_CMD_COMPONENT_ARM_DISARM`), `Takeoff 10m` (`MAV_CMD_NAV_TAKEOFF`) — ghi đầy đủ `COMMAND_ACK` và xác nhận mode/arm qua `HEARTBEAT`, độ cao qua `LOCAL_POSITION_NED`.
4. Gửi setpoint **Vị trí** (`SET_POSITION_TARGET_LOCAL_NED`, `type_mask = 0x0DF8`) bay `+15 m` về phía Bắc và xác nhận sai số 3D $\le 1.0\text{ m}$ qua telemetry.
5. Gửi luồng setpoint **Vận tốc** (`SET_POSITION_TARGET_LOCAL_NED`, `type_mask = 0x0DC7`) bay `+3.0 m/s` về phía Đông trong `5.0 s` ở tần số `10 Hz` qua `QTimer`, xác nhận vận tốc thực tế `Vy` qua telemetry.
6. **Dừng luồng vận tốc** và ghi log mỗi `0.5 s` trong `7.0 s` để kiểm chứng cơ chế an toàn `GUID_TIMEOUT` (3.0 s): Copter tự động phanh giảm tốc về đứng yên hover (`SpeedXY ≈ 0 m/s`).
7. Chuyển mode `LAND` (`MAV_CMD_DO_SET_MODE`, ghi `COMMAND_ACK` & xác nhận qua `HEARTBEAT`), chờ chạm đất và tự động `DISARMED`.
