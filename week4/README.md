# Tuần 4 — Lập trình Lua Scripting trên ArduPilot

← Quay về [README.md gốc](../README.md) | Báo cáo chi tiết: [INTERN_REPORT.docx](../INTERN_REPORT.docx)

Tuần 4 triển khai logic bay tự động **chạy trực tiếp bên trong firmware ArduCopter** thông qua **Lua Scripting Sandbox** (không cần Companion Computer, không cần biên dịch lại C++), sau đó kiểm chứng khả năng **đổi hành vi bay chỉ bằng sửa tham số** thông qua ứng dụng giám sát thụ động C++/Qt [qt_lua_monitor](./qt_lua_monitor/).

---

## 1. Thao tác từng bước tạo file (Blueprint theo thứ tự phụ thuộc)

### Bước 1 — Tạo cấu trúc thư mục
```bash
mkdir -p /home/nxd/INTERN_TERM/week4/{scripts,qt_lua_monitor/src,logs}
```

### Bước 2 — Tạo 2 file tham số SITL: [sitl_lua.parm](./sitl_lua.parm) & [sitl_lua_modified.parm](./sitl_lua_modified.parm)
- **`sitl_lua.parm`** (Lượt 1 — tham số mặc định):
  - Bắt buộc bật Lua Sandbox: `SCR_ENABLE 1`, cấp RAM `SCR_HEAP_SIZE 102400`.
  - Khai báo `SCR_USER1 0`, `SCR_USER2 0` (để script dùng mặc định `ALT = 10 m, DIST = 15 m`), kèm cấu hình GeoFence và tốc độ bay.
- **`sitl_lua_modified.parm`** (Lượt 2 — ghi đè không cần sửa code):
  - `SCR_USER1 16` (ghi đè `ALT = 16.0 m`).
  - `SCR_USER2 25` (ghi đè `DIST = 25.0 m`).

### Bước 3 — Tạo script Lua điều khiển nội bộ [scripts/xb_guided_demo.lua](./scripts/xb_guided_demo.lua)
- **Mục đích**: Tự thực hiện trọn vẹn chu trình `WAIT_PREARM -> SET_GUIDED -> ARM -> TAKEOFF -> FLY_NORTH -> HOLD 2s -> RETURN_HOME -> LAND -> DISARMED -> DONE` ngay trên Autopilot.
- **Điểm mấu chốt bắt buộc phải có**:
  1. Đăng ký bảng tham số riêng `XB_` (Key = `74`, 4 tham số: `XB_RUN`, `XB_ALT`, `XB_DIST`, `XB_HOLD`) và hỗ trợ ghi đè qua `SCR_USER1/2`:
     ```lua
     assert(param:add_table(74, "XB_", 4), "[XB_LUA] Không thể tạo bảng tham số XB_")
     assert(param:add_param(74, 1, "RUN",  1))
     assert(param:add_param(74, 2, "ALT",  10.0))
     assert(param:add_param(74, 3, "DIST", 15.0))
     assert(param:add_param(74, 4, "HOLD", 2.0))
     ```
  2. **Mô hình callback định kỳ `2 Hz`**: Không dùng `while true` (sẽ vượt `SCR_VM_I_COUNT`); mỗi lần gọi `update()` chạy nhanh rồi trả về `return update, 500`.
  3. **Kết thúc sạch**: Ở trạng thái `STAGE_DONE`, dùng `return` (trả về 0 giá trị) thay vì `return nil` để tránh lỗi `bad result count`.
  4. Giữ chuỗi `gcs:send_text()` <= 48 ký tự để không bị cắt gói `STATUSTEXT` (giới hạn 50 byte trong MAVLink).

### Bước 4 — Tạo app giám sát thụ động C++/Qt [qt_lua_monitor/](./qt_lua_monitor/)
- **Thứ tự tạo file**: `LuaMonitorApp.h` → `LuaMonitorApp.cpp` → `main.cpp` → `CMakeLists.txt`.
- **Điểm mấu chốt**: App **chỉ lắng nghe** UDP `14551` (`HEARTBEAT`, `LOCAL_POSITION_NED`, `STATUSTEXT`), tuyệt đối **không gửi lệnh bay** — đảm bảo 100% hành vi bay do Lua điều khiển. Ghi nhận `MaxAlt`, `MaxNorthX`, vị trí hạ cánh và thời gian thực thi.

### Bước 5 — Tạo 2 script chạy [run_sitl_lua.sh](./run_sitl_lua.sh) & [run_week4_demo.sh](./run_week4_demo.sh)
- **`run_sitl_lua.sh`**: Tự tạo sạch `sitl_run/scripts/` và copy `scripts/xb_guided_demo.lua` vào đó để ArduCopter tự nạp khi khởi động; hỗ trợ `--headless` và nhận file `.parm` bổ sung (Lượt 2).
- **`run_week4_demo.sh`**: Build `qt_lua_monitor`, dọn tiến trình `arducopter` cũ, chạy tự động `run1` và `run2` và xuất log vào `logs/`.
```bash
chmod +x /home/nxd/INTERN_TERM/week4/run_sitl_lua.sh /home/nxd/INTERN_TERM/week4/run_week4_demo.sh
```

---

## 2. Cấu trúc & Chức năng từng Module

```text
week4/
├── README.md                    # Tài liệu Tuần 4 (bạn đang đọc)
├── 01_kien_thuc_tuan4.md        # Lý thuyết Lua Sandbox, callback & API ArduPilot
├── week4_report_template.md     # Mẫu báo cáo Tuần 4
├── sitl_lua.parm                # Tham số Lượt 1 (SCR_ENABLE=1, ALT=10m, DIST=15m)
├── sitl_lua_modified.parm       # Tham số Lượt 2 (SCR_USER1=16, SCR_USER2=25)
├── run_sitl_lua.sh              # Copy Lua vào sitl_run/scripts/ và chạy SITL
├── run_week4_demo.sh            # Tự động build monitor và chạy 2 lượt (run1, run2)
├── scripts/
│   └── xb_guided_demo.lua       # State machine 9 chặng chạy nội bộ trên ArduCopter
├── qt_lua_monitor/              # App C++/Qt chỉ lắng nghe UDP 14551
│   ├── CMakeLists.txt
│   └── src/ (main.cpp, LuaMonitorApp.h, LuaMonitorApp.cpp)
├── logs/                        # Log các lượt chạy SITL và qt_lua_monitor
└── sitl_run/                    # Thư mục runtime (scripts/xb_guided_demo.lua, eeprom.bin, logs/)
```

| Tài liệu / Module | Chức năng |
| :--- | :--- |
| [scripts/xb_guided_demo.lua](./scripts/xb_guided_demo.lua) | Tự động bay `GUIDED`, hỗ trợ tham số `XB_*` và ghi đè qua `SCR_USER1/2`. |
| [qt_lua_monitor/](./qt_lua_monitor/) | Ứng dụng C++/Qt kiểm chứng độc lập bằng dữ liệu telemetry thực tế từ SITL. |
| [01_kien_thuc_tuan4.md](./01_kien_thuc_tuan4.md) & [week4_report_template.md](./week4_report_template.md) | Tài liệu lý thuyết và mẫu báo cáo được giữ nguyên để ôn tập/nộp kèm. |

---

## 3. Setup, Cách chạy & Kết quả

### Build app giám sát C++/Qt
```bash
cd /home/nxd/INTERN_TERM/week4/qt_lua_monitor
cmake -S . -B build && cmake --build build -j$(nproc)
```

### Cách chạy 1 — Tự động cả 2 lượt
```bash
/home/nxd/INTERN_TERM/week4/run_week4_demo.sh
# Hoặc chạy riêng từng lượt:
/home/nxd/INTERN_TERM/week4/run_week4_demo.sh run1
/home/nxd/INTERN_TERM/week4/run_week4_demo.sh run2
```

### Cách chạy 2 — Mở 2 Terminal & tự sửa tham số trên MAVProxy
1. **Terminal 1 (SITL + Lua + MAVProxy Map)**:
   ```bash
   /home/nxd/INTERN_TERM/week4/run_sitl_lua.sh
   ```
2. **Terminal 2 (App Qt giám sát)**:
   ```bash
   /home/nxd/INTERN_TERM/week4/qt_lua_monitor/build/qt_lua_monitor --port 14551
   ```
3. Sau khi Lượt 1 hạ cánh & disarm, mở lại Terminal 2 rồi gõ trong MAVProxy (Terminal 1):
   ```text
   param set XB_ALT 16
   param set XB_DIST 25
   scripting restart
   ```

### Kết quả kiểm chứng 2 lượt (trích bảng xác nhận trong [INTERN_REPORT.docx](../INTERN_REPORT.docx))

| Tiêu chí | Lượt 1 (`sitl_lua.parm`) | Lượt 2 (`sitl_lua_modified.parm`) |
| :--- | :--- | :--- |
| Tham số hiệu lực | `ALT = 10.0 m`, `DIST = 15.0 m`, `HOLD = 2.0 s` | `ALT = 16.0 m`, `DIST = 25.0 m`, `HOLD = 2.0 s` |
| Đo đạc từ `qt_lua_monitor` | **`MaxAlt = 10.01 m`**, **`MaxNorthX = 15.34 m`** | **`MaxAlt = 16.01 m`**, **`MaxNorthX = 25.59 m`** |
| Điểm hạ cánh & thời gian | `X = -0.27 m, Y = 0.01 m` (`87.1 s`) | `X = -0.32 m, Y = 0.02 m` (`98.0 s`) |
| Xác nhận Lua | `[XB_LUA] MISSION COMPLETE! Alt=10.0m Dist=15.0m` | `[XB_LUA] MISSION COMPLETE! Alt=16.0m Dist=25.0m` |

---

## 4. Troubleshooting — Các lỗi thực tế đã gặp & cách khắc phục

| Hiện tượng lỗi | Nguyên nhân | Cách khắc phục |
| :--- | :--- | :--- |
| `The bound address is already in use` trên cổng `14551` *(đã ghi nhận trong [logs/lua_run1_default.log](./logs/lua_run1_default.log))* | Tiến trình `qt_lua_monitor` cũ chưa tắt khi khởi chạy lượt mới. | Đóng cửa sổ terminal cũ hoặc chạy `pkill -f qt_lua_monitor` trước khi chạy lại. |
| `Quá thời gian giám sát (180.0 s) mà Lua chưa hoàn thành!` *(ghi nhận trong [logs/lua_run2_modified.log](./logs/lua_run2_modified.log) & [logs/lua_monitor.log](./logs/lua_monitor.log))* | Chạy lại SITL chưa dọn sạch tiến trình cũ khiến Lua chờ Pre-Arm/EKF hoặc bị `Disarm` sau `DISARM_DELAY=10s` khi chưa kịp `TAKEOFF`. | Đảm bảo chỉ có 1 tiến trình `arducopter` chạy, dùng [run_week4_demo.sh](./run_week4_demo.sh) để tự dọn PID và đợi EKF hội tụ hoàn toàn. |
| Script báo lỗi `bad result count` khi kết thúc | Trả về `return nil` ở callback cuối thay vì không trả về giá trị nào. | Dùng đúng `return` (0 giá trị) như dòng 242 của [xb_guided_demo.lua](./scripts/xb_guided_demo.lua). |
| Lua bị ArduPilot dừng đột ngột (vượt `SCR_VM_I_COUNT`) | Viết vòng lặp chặn `while true` bên trong script. | Luôn dùng callback định kỳ `return update, 500`. |
| ArduCopter không nạp được script Lua | File `.lua` chưa nằm trong thư mục `scripts/` tại cwd của tiến trình `arducopter`. | Luôn khởi chạy qua [run_sitl_lua.sh](./run_sitl_lua.sh) (tự tạo `sitl_run/scripts/` và copy file). |
| Thông báo `[XB_LUA]` bị cắt cụt trên GCS | Gói MAVLink `STATUSTEXT` giới hạn tối đa `50` ký tự. | Giữ nội dung `gcs:send_text()` <= `48` ký tự. |
