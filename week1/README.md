# Tuần 1 — Khởi chạy ArduCopter SITL & Điều khiển thủ công MAVProxy

← Quay về [README.md gốc](../README.md) | Báo cáo chi tiết: [INTERN_REPORT.docx](../INTERN_REPORT.docx)

Tuần 1 tập trung thiết lập và xác minh môi trường mô phỏng **ArduCopter SITL**, làm quen với **MAVProxy** (Console/Map), các **Flight Modes** cốt lõi và tùy chọn kết nối với **Gazebo Sim 8** qua giao thức JSON.

---

## 1. Thao tác từng bước tạo file (Blueprint từ con số 0)

### Bước 1 — Tạo thư mục làm việc
```bash
mkdir -p /home/nxd/INTERN_TERM/week1
cd /home/nxd/INTERN_TERM/week1
```

### Bước 2 — Tạo script khởi chạy [run_sitl.sh](./run_sitl.sh)
- **Mục đích**: Chuẩn hóa lệnh gọi `sim_vehicle.py` để không phải nhớ đường dẫn dài mỗi lần chạy; hỗ trợ cả 2 chế độ: **SITL thuần** (mặc định) và **SITL + Gazebo Sim 8** (`--gazebo`).
- **Điểm mấu chốt bắt buộc phải có**:
  1. `export PATH="$HOME/.local/bin:$PATH"` để đảm bảo shell tìm thấy `mavproxy.py` (thường được `pip install --user` đặt tại `~/.local/bin`).
  2. Kiểm tra sự tồn tại của `$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py` trước khi chạy.
  3. Dùng `exec` để thay thế tiến trình bash bằng `sim_vehicle.py`, giúp tín hiệu `Ctrl+C` truyền thẳng và tắt sạch mô phỏng.
- **Đoạn mã trọng tâm**:
  ```bash
  export PATH="$HOME/.local/bin:$PATH"
  if [[ "${1:-}" == "--gazebo" ]]; then
    exec Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map
  else
    exec Tools/autotest/sim_vehicle.py -v ArduCopter --console --map
  fi
  ```

### Bước 3 — Cấp quyền thực thi
```bash
chmod +x /home/nxd/INTERN_TERM/week1/run_sitl.sh
```

---

## 2. Cấu trúc & Chức năng từng Module

```text
week1/
├── README.md      # Tài liệu hướng dẫn dựng, chạy và xử lý lỗi Tuần 1
└── run_sitl.sh    # Script wrapper khởi chạy ArduCopter SITL (thuần hoặc --gazebo)
```

| Thành phần | Vai trò trong hệ thống |
| :--- | :--- |
| [run_sitl.sh](./run_sitl.sh) | Kiểm tra môi trường `~/ardupilot`, nạp `PATH` cho `mavproxy.py`, khởi chạy ArduCopter SITL với `--console --map` (mặc định `quad`, hoặc `gazebo-iris --model JSON` khi truyền `--gazebo`). |
| **ArduCopter SITL** *(bên ngoài, `~/ardupilot`)* | Chạy mã nguồn firmware bay thật trên PC, mô phỏng cảm biến IMU, GPS, Baro, EKF3 và vật lý bay. |
| **MAVProxy** *(`~/.local/bin/mavproxy.py`)* | Trạm điều khiển mặt đất (GCS) dòng lệnh: vừa hiển thị Console/Map, vừa là cầu nối gửi lệnh `mode`, `arm`, `takeoff` qua MAVLink. |

### Các Flight Modes cốt lõi cần nắm ở Tuần 1
- `STABILIZE`: Tự cân bằng góc nghiêng, không giữ độ cao (dùng tay ga thủ công).
- `ALT_HOLD`: Tự giữ độ cao bằng Barometer, không giữ vị trí ngang.
- `LOITER`: Tự giữ cả độ cao lẫn vị trí ngang bằng GPS + EKF.
- `GUIDED`: Nhận lệnh điều khiển tự động (vị trí/vận tốc/takeoff) từ GCS hoặc Companion Computer (Python/C++/Lua).
- `LAND`: Hạ cánh thẳng đứng tại chỗ và tự động `DISARMED` khi chạm đất.
- `RTL`: Tự bay về điểm `Home` và hạ cánh an toàn.

---

## 3. Setup, Cách chạy & Kết quả

### Setup yêu cầu
- Đã clone và build `ArduCopter SITL` tại `~/ardupilot`.
- Đã cài `MAVProxy` và `pymavlink` vào Python 3 (`~/.local/bin/mavproxy.py`).
- *(Tùy chọn `--gazebo`)*: Đã build plugin `~/ardupilot_gazebo/build` và cài Gazebo Sim 8.

### Cách chạy 1 — SITL thuần kèm MAVProxy Console & Map
```bash
/home/nxd/INTERN_TERM/week1/run_sitl.sh
```
Đợi Console hiển thị `GPS: 3D Fix` và `EKF3 IMU0 is using GPS`, sau đó gõ tuần tự trong cửa sổ MAVProxy:
```text
status
mode guided
arm throttle
takeoff 10
mode land
```

### Cách chạy 2 — Kết nối Gazebo Sim 8 (`gazebo-iris`)
- **Terminal 1 (Gazebo Sim 8)**:
  ```bash
  export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
  export GZ_SIM_RESOURCE_PATH="$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH:-}"
  gz sim -v4 -r iris_runway.sdf
  ```
- **Terminal 2 (ArduCopter SITL JSON)**:
  ```bash
  /home/nxd/INTERN_TERM/week1/run_sitl.sh --gazebo
  ```

### Kết quả kiểm chứng
- Khởi chạy thành công ArduCopter SITL + MAVProxy Console/Map (và cầu nối JSON với Gazebo Sim 8).
- Thực hiện hoàn chỉnh chu trình bay thủ công: `GUIDED -> ARM -> TAKEOFF 10 m -> LAND -> DISARMED`.

---

## 4. Troubleshooting — Các lỗi thực tế đã gặp & cách khắc phục

| Hiện tượng lỗi | Nguyên nhân | Cách khắc phục |
| :--- | :--- | :--- |
| `mavproxy.py: command not found` | Thư mục `~/.local/bin` chưa có trong biến `PATH` của shell. | Đã thêm `export PATH="$HOME/.local/bin:$PATH"` ngay đầu [run_sitl.sh](./run_sitl.sh). |
| `PreArm: Need Position Estimate` / không thể `arm throttle` | Gửi lệnh `arm` quá sớm trước khi EKF3 hội tụ và khóa GPS. | Đợi Console báo đủ `GPS: 3D Fix` và `EKF3 IMU0 is using GPS` rồi mới chuyển `mode guided` và `arm throttle`. |
| Gazebo không tìm thấy model `iris_runway.sdf` hoặc không nạp `ArduPilotPlugin` | Chưa thiết lập `GZ_SIM_SYSTEM_PLUGIN_PATH` và `GZ_SIM_RESOURCE_PATH`. | Export đủ 2 biến môi trường trỏ tới `~/ardupilot_gazebo/{build,models,worlds}` trước khi gọi `gz sim`. |
| Drone tự `disarm` sau khi `arm` | Quá thời gian `DISARM_DELAY` (mặc định `10 s`) mà chưa gửi `takeoff`. | Gõ lệnh `takeoff 10` ngay sau khi xác nhận `ARMED`. |
