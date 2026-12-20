# Báo cáo Thực hành Tuần 4 — Lập trình Lua trên ArduPilot

**Họ và tên:** `<Điền tên của bạn>`  
**Ngày thực hiện:** `2026-11-30`  
**Môi trường:** Ubuntu 22.04 | ArduCopter SITL (`AP_Scripting` Lua Engine) | C++/Qt Monitor (`qt_lua_monitor`)  
**Tài liệu tham chiếu:**
- [ArduPilot Lua Scripts](https://ardupilot.org/copter/docs/common-lua-scripts.html)
- [Script Setup and Use Examples (Step-by-Step)](https://ardupilot.org/copter/docs/common-scripting-step-by-step.html)

---

## 1. Mục tiêu & Tiêu chí Nghiệm thu Tuần 4
- Bật **`SCR_ENABLE = 1`**, cấp phát bộ nhớ `SCR_HEAP_SIZE`, nạp file `.lua` vào thư mục `scripts/` của SITL.
- Viết callback định kỳ (`return update, 500`), đọc trạng thái (`arming`, `vehicle:get_mode`), độ cao & tọa độ (`ahrs:get_relative_position_NED_origin`), gọi API điều khiển bay ArduPilot và gửi thông báo về GCS bằng `gcs:send_text()`.
- **Tiêu chí đạt**:
  1. Script Lua tự thực thi trọn vẹn một hành vi `GUIDED` trong SITL (không cần gửi lệnh bay từ ngoài).
  2. Sửa tham số của script, chạy lại và **xác nhận sự thay đổi kết quả từ GCS hoặc app C++/Qt**.

---

## 2. Thiết kế Script Lua & App Giám sát C++/Qt

- **Script Lua tự hành**: [scripts/xb_guided_demo.lua](file:///home/nxd/INTERN_TERM/week4/scripts/xb_guided_demo.lua)
  - Đăng ký bảng tham số riêng tiền tố **`XB_`** (`param:add_table(74, "XB_", 4)`): `XB_RUN`, `XB_ALT` (10.0 m), `XB_DIST` (15.0 m), `XB_HOLD` (2.0 s) và hỗ trợ ghi đè nhanh qua `SCR_USER1` / `SCR_USER2`.
  - Callback định kỳ `update()` chạy ở **2 Hz (`500 ms`)** thực hiện máy trạng thái 8 bước ngay trên ArduCopter:
    1. `WAIT_PREARM`: Chờ `arming:pre_arm_checks()` và `ahrs:get_relative_position_NED_origin() ~= nil`.
    2. `SET_GUIDED`: Gọi `vehicle:set_mode(4)` (`GUIDED`).
    3. `ARM`: Gọi `arming:arm()` và xác nhận `arming:is_armed()`.
    4. `TAKEOFF`: Gọi `vehicle:start_takeoff(active_alt)`, theo dõi `-ned:z()` đạt `active_alt - 0.5 m`.
    5. `FLY_NORTH`: Gọi `vehicle:set_target_pos_NED(Vector3f(x0 + active_dist, y0, -active_alt), ...)` tới khi sai số 3D $\le 1.0\text{ m}$.
    6. `HOLD`: Hover giữ vị trí trong `active_hold` giây (đo bằng `millis()`).
    7. `RETURN_HOME`: Gọi `vehicle:set_target_pos_NED` quay về gốc `(x0, y0, -active_alt)`.
    8. `LAND`: Gọi `vehicle:set_mode(9)` (`LAND`), chờ chạm đất + tự động disarm rồi gửi `"[XB_LUA] MISSION COMPLETE! ..."` và kết thúc callback sạch bằng `return` (0 giá trị trả về, không phát sinh cảnh báo `bad result count`).
- **App giám sát C++/Qt (chỉ lắng nghe)**: [qt_lua_monitor/](file:///home/nxd/INTERN_TERM/week4/qt_lua_monitor/CMakeLists.txt)
  - Lắng nghe cổng UDP `14551`, **không gửi bất kỳ lệnh bay nào**, ghi toàn bộ thông báo `[LUA_GCS]` từ `gcs:send_text()`, chuyển đổi mode/arm từ `HEARTBEAT` và đo đạc `MaxAlt`, `MaxNorthX` từ `LOCAL_POSITION_NED`.

---

## 3. Đối chiếu Kết quả 2 Lượt Kiểm thử Thực tế trên SITL (Xác nhận bởi App Qt)

Lệnh chạy tự động cả 2 lượt:
```bash
/home/nxd/INTERN_TERM/week4/run_week4_demo.sh
```

| Hạng mục đối chiếu | Lượt 1 — Tham số gốc (`sitl_lua.parm`) | Lượt 2 — Sau khi sửa tham số (`sitl_lua_modified.parm`) |
| :--- | :--- | :--- |
| **Tham số đầu vào** | `ALT = 10.0 m`, `DIST = 15.0 m`, `HOLD = 2.0 s` | `ALT = 16.0 m`, `DIST = 25.0 m`, `HOLD = 2.0 s` *(ghi đè `SCR_USER1=16, SCR_USER2=25`)* |
| **Thông báo khởi tạo Lua (`gcs:send_text`)** | `[XB_LUA] Loaded! ALT=10.0m DIST=15.0m HOLD=2.0s` | `[XB_LUA] Loaded! ALT=16.0m DIST=25.0m HOLD=2.0s` |
| **Chuyển mode ghi nhận qua `HEARTBEAT`** | `STABILIZE (0) -> GUIDED (4) -> LAND (9)` | `STABILIZE (0) -> GUIDED (4) -> LAND (9)` |
| **Độ cao cực đại đo từ app Qt (`MaxAlt`)** | **`10.01 m`** *(mục tiêu `10.0 m`)* | **`16.01 m`** *(mục tiêu `16.0 m`)* |
| **Quãng đường Bắc cực đại (`MaxNorthX`)** | **`15.34 m`** *(mục tiêu `15.0 m`)* | **`25.59 m`** *(mục tiêu `25.0 m`)* |
| **Điểm hạ cánh & Disarm** | Về Home `(X=-0.27m, Y=0.01m)`, tự `DISARMED` | Về Home `(X=-0.32m, Y=0.02m)`, tự `DISARMED` |
| **Thông báo hoàn thành từ Lua** | `[XB_LUA] MISSION COMPLETE! Alt=10.0m Dist=15.0m` | `[XB_LUA] MISSION COMPLETE! Alt=16.0m Dist=25.0m` |
| **Tổng thời gian & File Log** | `87.1 s` — [logs/lua_run1_default.log](file:///home/nxd/INTERN_TERM/week4/logs/lua_run1_default.log) | `98.0 s` — [logs/lua_run2_modified.log](file:///home/nxd/INTERN_TERM/week4/logs/lua_run2_modified.log) |

### Hình ảnh Kết quả Mô phỏng Tuần 4 *(Chèn ảnh của bạn vào đây)*
- **Ảnh 4.1 — Lần chạy 1 (Tham số gốc `ALT=10m, DIST=15m`): MAVProxy Map & Console**:
  > `[CHÈN ẢNH TẠI ĐÂY: Lưu vào week4/images/01_lua_run1_map_console.png]`
  <!-- ![Lần chạy 1 - Map và Console](./images/01_lua_run1_map_console.png) -->
- **Ảnh 4.2 — Lần chạy 1: Xác nhận từ Terminal App Qt (`MaxAlt ≈ 10m, MaxNorthX ≈ 15m`)**:
  > `[CHÈN ẢNH TẠI ĐÂY: Lưu vào week4/images/02_lua_run1_qt_log.png]`
  <!-- ![Lần chạy 1 - App Qt Monitor](./images/02_lua_run1_qt_log.png) -->
- **Ảnh 4.3 — Thao tác sửa tham số (`param set XB_ALT 16`, `param set XB_DIST 25`, `scripting restart`)**:
  > `[CHÈN ẢNH TẠI ĐÂY: Lưu vào week4/images/03_lua_param_modify.png]`
  <!-- ![Lần chạy 2 - Sửa tham số](./images/03_lua_param_modify.png) -->
- **Ảnh 4.4 — Lần chạy 2 (Sau khi sửa `ALT=16m, DIST=25m`): MAVProxy Map & Console**:
  > `[CHÈN ẢNH TẠI ĐÂY: Lưu vào week4/images/04_lua_run2_map_console.png]`
  <!-- ![Lần chạy 2 - Map và Console](./images/04_lua_run2_map_console.png) -->
- **Ảnh 4.5 — Lần chạy 2: Xác nhận từ Terminal App Qt (`MaxAlt ≈ 16m, MaxNorthX ≈ 25m`)**:
  > `[CHÈN ẢNH TẠI ĐÂY: Lưu vào week4/images/05_lua_run2_qt_log.png]`
  <!-- ![Lần chạy 2 - App Qt Monitor](./images/05_lua_run2_qt_log.png) -->

---

## 4. Danh mục Bàn giao & Tự đánh giá Tuần 4
- [x] **Tài liệu kiến thức Lua ArduPilot**: [01_kien_thuc_tuan4.md](file:///home/nxd/INTERN_TERM/week4/01_kien_thuc_tuan4.md)
- [x] **Script Lua tự hành**: [scripts/xb_guided_demo.lua](file:///home/nxd/INTERN_TERM/week4/scripts/xb_guided_demo.lua)
- [x] **Cấu hình SITL & Lệnh chạy**: [sitl_lua.parm](file:///home/nxd/INTERN_TERM/week4/sitl_lua.parm), [sitl_lua_modified.parm](file:///home/nxd/INTERN_TERM/week4/sitl_lua_modified.parm), [run_sitl_lua.sh](file:///home/nxd/INTERN_TERM/week4/run_sitl_lua.sh), [run_week4_demo.sh](file:///home/nxd/INTERN_TERM/week4/run_week4_demo.sh), [README.md](file:///home/nxd/INTERN_TERM/week4/README.md)
- [x] **App giám sát C++/Qt**: [qt_lua_monitor/](file:///home/nxd/INTERN_TERM/week4/qt_lua_monitor/CMakeLists.txt)
- [x] **Log xác nhận 2 lượt chạy**: [lua_run1_default.log](file:///home/nxd/INTERN_TERM/week4/logs/lua_run1_default.log) & [lua_run2_modified.log](file:///home/nxd/INTERN_TERM/week4/logs/lua_run2_modified.log)

**Kết luận Tuần 4:** `[x] ĐẠT`
