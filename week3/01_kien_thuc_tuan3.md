# Kiến thức nền tảng Tuần 3: C++/Qt 6, CMake, `QUdpSocket`, `QTimer` và MAVLink 2

Tài liệu này tổng hợp đầy đủ lý thuyết cốt lõi của **Tuần 3** trong lộ trình đào tạo ArduPilot cho XB Dev, tham chiếu từ:
- [Getting started with CMake — Qt 6](https://doc.qt.io/qt-6/cmake-get-started.html)
- [QUdpSocket Class — Qt 6](https://doc.qt.io/qt-6/qudpsocket.html)
- [Heartbeat/Connection Protocol — MAVLink Guide](https://mavlink.io/en/services/heartbeat.html)
- [Copter Commands in Guided Mode — ArduPilot Dev](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)

---

## 1. Cài đặt môi trường Qt 6, Qt Creator & CMake trên Ubuntu 22.04

Trên Ubuntu 22.04 (Jammy), các gói Qt 6 và Qt Creator có sẵn trong kho `apt` chính thức:

```bash
sudo apt update
sudo apt install -y build-essential cmake qt6-base-dev qtcreator
```

- **Kiểm tra sau khi cài**:
  ```bash
  cmake --version
  g++ --version
  qmake6 --version
  ```
- **Thư viện MAVLink v2.0 C (header-only)**:
  - Đã được ArduPilot tự động sinh ra khi build SITL tại:
    `/home/nxd/ardupilot/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0`
  - Chỉ cần include `<ardupilotmega/mavlink.h>` (bộ dialect đầy đủ của ArduPilot, kế thừa toàn bộ `common.xml` và `minimal.xml`) mà không cần biên dịch thư viện `.so`/`.a` riêng.

---

## 2. Kiến trúc ứng dụng Console C++ với Qt 6 & CMake

### 2.1. Cấu hình `CMakeLists.txt` theo chuẩn Qt 6 (tương thích ngược Qt 5)
Theo tài liệu [Getting started with CMake (Qt 6)](https://doc.qt.io/qt-6/cmake-get-started.html):
- Qt 6 yêu cầu tối thiểu **C++17** (`set(CMAKE_CXX_STANDARD 17)` và `set(CMAKE_CXX_STANDARD_REQUIRED ON)`).
- Bật `set(CMAKE_AUTOMOC ON)` để CMake tự động chạy công cụ Meta-Object Compiler (`moc`) cho các lớp kế thừa `QObject` có macro `Q_OBJECT`, `signals:` và `slots:`.
- Dùng `find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Network)` để tự động ưu tiên **Qt 6** (nếu đã cài `qt6-base-dev`) và vẫn biên dịch được trên **Qt 5** (`qtbase5-dev`) mà không phải sửa code.
- Liên kết thư viện: `target_link_libraries(<target> PRIVATE Qt${QT_VERSION_MAJOR}::Core Qt${QT_VERSION_MAJOR}::Network)`.

### 2.2. Mô hình lập trình hướng sự kiện (Event Loop) với `QCoreApplication`, `QUdpSocket` & `QTimer`

Khác với script Python tuần 2 dùng vòng lặp `while True` kết hợp `blocking recv`, ứng dụng Qt chuẩn hoạt động **bất đồng bộ (non-blocking)** trên vòng lặp sự kiện `QCoreApplication::exec()`:

1. **`QUdpSocket` (Giao tiếp UDP)**:
   - Bind vào một cổng cục bộ (ví dụ `14551`) bằng `socket->bind(QHostAddress::AnyIPv4, port)`.
   - Khi có gói tin UDP gửi tới từ SITL/MAVProxy, Qt tự phát tín hiệu **`readyRead()`**.
   - Trong slot `onReadyRead()`, dùng vòng lặp `while (socket->hasPendingDatagrams())` gọi `receiveDatagram()`, lấy `senderAddress()` + `senderPort()` của đối tác gửi để phản hồi, và truyền từng byte vào hàm giải mã MAVLink C `mavlink_parse_char(MAVLINK_COMM_0, byte, &msg, &status)`.
   - Khi cần gửi gói tin MAVLink, đóng gói bằng `mavlink_msg_*_pack(...)` → tuần tự hóa ra buffer byte bằng `mavlink_msg_to_send_buffer(buf, &msg)` → gửi đi bằng `socket->writeDatagram(...)`.

2. **`QTimer` (Lập lịch định kỳ không chặn luồng)**:
   - **Heartbeat Timer (`1000 ms` = 1 Hz)**: Phát bản tin `HEARTBEAT` của Companion Computer và kiểm tra xem có bị mất `HEARTBEAT` từ Autopilot quá ngưỡng (ví dụ `5.0 s`) hay không.
   - **Control / State Machine Timer (`100 ms` = 10 Hz)**: Điều phối máy trạng thái (State Machine) qua từng chặng bay, gửi lặp lại setpoint `SET_POSITION_TARGET_LOCAL_NED` ở tần số `10 Hz` và giám sát `Stage Timeout`.
   - **Telemetry Log Timer (`500 ms` = 2 Hz)**: In log vị trí `(X, Y, Alt)` và vận tốc `(Vx, Vy, Vz)` đều đặn, đặc biệt hữu ích khi quan sát quá trình phanh dừng sau khi ngắt luồng vận tốc.

---

## 3. Giải thích các khái niệm cốt lõi của MAVLink 2

### 3.1. `HEARTBEAT` (Message ID `0`) & Giao thức kết nối
Theo [MAVLink Heartbeat Protocol](https://mavlink.io/en/services/heartbeat.html):
- Là gói tin được mọi thành phần trên mạng MAVLink phát định kỳ (thường `1 Hz`) để quảng bá sự hiện diện.
- **Công dụng**:
  1. Phát hiện thiết bị đang kết nối và nhận biết mất kết nối (*connection timeout*) khi không nhận được `HEARTBEAT` liên tiếp.
  2. Nhận biết loại phương tiện (`type`: `MAV_TYPE_QUADROTOR = 2`, `MAV_TYPE_GCS = 6`, `MAV_TYPE_ONBOARD_CONTROLLER = 18`), stack điều khiển (`autopilot`: `MAV_AUTOPILOT_ARDUPILOTMEGA = 3`).
  3. **Kiểm tra trạng thái Arm và Flight Mode thực tế**:
     - Trạng thái Arm: kiểm tra bit `base_mode & MAV_MODE_FLAG_SAFETY_ARMED` (`0x80`).
     - Chế độ bay ArduCopter: đọc trường `custom_mode` (`0 = STABILIZE`, `4 = GUIDED`, `6 = RTL`, `9 = LAND`).

### 3.2. `System ID` (`sysid`) và `Component ID` (`compid`)
Mỗi thực thể trong mạng MAVLink được định danh duy nhất bằng cặp `(sysid, compid)` (mỗi giá trị 1 byte `1..255`):
- **`System ID` (`sysid`)**: Định danh **cả một hệ thống/phương tiện** (ví dụ Drone 1 có `sysid = 1`, Drone 2 có `sysid = 2`; GCS / Companion độc lập thường dùng `sysid = 255` hoặc cùng `sysid` với drone nếu gắn trên thân).
- **`Component ID` (`compid`)**: Định danh **thành phần cụ thể** bên trong hệ thống đó:
  - `MAV_COMP_ID_AUTOPILOT1 = 1`: Flight Controller (ArduCopter).
  - `MAV_COMP_ID_ONBOARD_COMPUTER = 191`: Máy tính đồng hành (app C++/Qt của chúng ta).
  - `MAV_COMP_ID_MISSIONPLANNER = 190`: Trạm mặt đất GCS.
- Khi lọc gói tin nhận được trong app C++, **luôn kiểm tra `msg.type != MAV_TYPE_GCS`** (và `msg.compid == MAV_COMP_ID_AUTOPILOT1`) để không nhận nhầm `HEARTBEAT` từ MAVProxy/GCS.

### 3.3. `COMMAND_ACK` (Message ID `77`)
- Là bản tin phản hồi cho các lệnh gửi bằng **`COMMAND_LONG` (ID `76`)** hoặc **`COMMAND_INT` (ID `75`)** như:
  - `MAV_CMD_DO_SET_MODE (176)` — chuyển mode `GUIDED` / `LAND` (dùng `COMMAND_LONG` thay vì `SET_MODE` cũ để chắc chắn nhận được `COMMAND_ACK`).
  - `MAV_CMD_COMPONENT_ARM_DISARM (400)` — Arm / Disarm động cơ.
  - `MAV_CMD_NAV_TAKEOFF (22)` — Cất cánh lên độ cao mục tiêu.
  - `MAV_CMD_SET_MESSAGE_INTERVAL (511)` — Đặt tần số phát gói tin telemetry.
- Trường `result` của `COMMAND_ACK` cho biết kết quả xử lý của Autopilot:
  - `0` (`MAV_RESULT_ACCEPTED`): Lệnh hợp lệ và đã được chấp nhận.
  - `1` (`MAV_RESULT_TEMPORARILY_REJECTED`): Tạm từ chối (ví dụ lỗi PreArm chưa xong).
  - `2` (`MAV_RESULT_DENIED`): Từ chối do tham số không hợp lệ.
  - `3` (`MAV_RESULT_UNSUPPORTED`): Lệnh không được hỗ trợ.
  - `4` (`MAV_RESULT_FAILED`): Thực thi thất bại.
  - `5` (`MAV_RESULT_IN_PROGRESS`): Đang thực thi.
- **Lưu ý quan trọng**: `COMMAND_ACK = ACCEPTED` chỉ xác nhận Autopilot **đã nhận lệnh**, ta vẫn phải kết hợp **kiểm tra `HEARTBEAT`** (mode đã đổi / đã `ARMED`) và **telemetry vị trí** (`LOCAL_POSITION_NED`) để xác nhận tác dụng vật lý thực tế.

### 3.4. Telemetry, Hệ tọa độ `LOCAL_NED`, `type_mask` và Timeout Setpoint
1. **Telemetry vị trí & vận tốc**:
   - **`LOCAL_POSITION_NED` (ID `32`)**: Trả về tọa độ `(x, y, z)` (mét) và vận tốc `(vx, vy, vz)` (m/s) trong hệ trục **North (+X), East (+Y), Down (+Z)** tính từ gốc EKF Origin.
   - Độ cao phía trên mặt đất là **`alt = -z`** (trục Z hướng xuống dưới).
2. **`SET_POSITION_TARGET_LOCAL_NED` (ID `84`) & `type_mask`**:
   - Dùng hệ tọa độ `MAV_FRAME_LOCAL_NED (1)`.
   - `type_mask` đánh dấu bit = `1` cho các trường **bị bỏ qua (ignore)**:
     - **Dạng Vị trí (`TYPEMASK_POSITION_ONLY`)**: `0x0DF8` (`3576`) → chỉ kích hoạt `(x, y, z)`, bỏ qua vận tốc, gia tốc, yaw và yaw_rate.
     - **Dạng Vận tốc (`TYPEMASK_VELOCITY_ONLY`)**: `0x0DC7` (`3527`) → chỉ kích hoạt `(vx, vy, vz)`, bỏ qua vị trí, gia tốc, yaw và yaw_rate.
   - *(Lưu ý: `SET_POSITION_TARGET_LOCAL_NED` là bản tin streaming, **không** trả về `COMMAND_ACK`; tác dụng của nó được xác nhận qua sự thay đổi vị trí/vận tốc trong telemetry `LOCAL_POSITION_NED` và bản tin phản hồi `POSITION_TARGET_LOCAL_NED` (ID `85`) nếu cần).*
3. **Cơ chế Timeout Setpoint (`GUID_TIMEOUT`)**:
   - Với setpoint **Vị trí (Position)**: Copter bay tới tọa độ đích rồi tự giữ vị trí tại đó vô thời hạn.
   - Với setpoint **Vận tốc (Velocity)** / Gia tốc / Attitude: ArduCopter yêu cầu Companion Computer phải gửi luồng lệnh liên tục (ví dụ `5–10 Hz`, ít nhất `1 Hz`).
   - Nếu app **dừng luồng vận tốc**, sau khoảng **`GUID_TIMEOUT` (mặc định `3.0 giây`)**, ArduCopter tự kích hoạt cơ chế an toàn: **tự động giảm tốc (phanh hãm) đưa vận tốc về `0 m/s` và giữ trạng thái đứng yên hover** thay vì tiếp tục trôi mãi mãi!
