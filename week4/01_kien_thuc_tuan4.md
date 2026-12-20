# Kiến thức nền tảng Tuần 4: Lập trình Lua trên ArduPilot

Tài liệu này tổng hợp đầy đủ kiến thức cốt lõi cho **Tuần 4** trong lộ trình đào tạo ArduPilot cho XB Dev, tham chiếu từ:
- [ArduPilot Lua Scripts](https://ardupilot.org/copter/docs/common-lua-scripts.html)
- [Script Setup and Use Examples (Step-by-Step)](https://ardupilot.org/copter/docs/common-scripting-step-by-step.html)
- Định nghĩa API nội bộ tại `/home/nxd/ardupilot/libraries/AP_Scripting/docs/docs.lua`

---

## 1. Bản chất của Lua Scripting trên ArduPilot

- **Khác biệt lớn nhất so với Python (Tuần 2) và C++/Qt (Tuần 3)**:
  - Ở Tuần 2 và Tuần 3, code điều khiển chạy trên **Companion Computer bên ngoài** và gửi lệnh vào ArduPilot qua đường truyền **MAVLink / UDP**.
  - Ở Tuần 4, **Lua script chạy trực tiếp bên trong Flight Controller (ArduPilot)** trong một môi trường **sandbox an toàn**, song song với mã nguồn điều khiển bay lõi — **không cần sửa/biên dịch lại firmware C++** và **không cần máy tính phụ bên ngoài**.
- **Ứng dụng thực tế trong hệ thống UAV**:
  - Viết các hành vi tự động tùy biến (`GUIDED` / failsafe / kích hoạt thiết bị phụ tải) có độ trễ cực thấp.
  - Viết driver phần cứng đơn giản hoặc các applet đọc công tắc RC (`RCx_OPTION = 300..315`).
  - Bảo vệ an toàn: Nếu script Lua bị lỗi cú pháp hoặc tràn bộ nhớ, luồng bay lõi của ArduPilot vẫn hoạt động bình thường không bị crash.

---

## 2. Kích hoạt và Nạp Lua Script vào SITL

### 2.1. Các tham số cấu hình trọng tâm (`SCR_*`)

| Tham số | Giá trị khuyến nghị | Ý nghĩa |
| :--- | :---: | :--- |
| **`SCR_ENABLE`** | `1` | Bật engine Lua Scripting (sau khi bật phải **reboot** hoặc khởi động lại SITL để nạp bộ tham số `SCR_*` còn lại và tạo thư mục `scripts/`). |
| **`SCR_HEAP_SIZE`** | `102400` *(100 KB)* | Dung lượng RAM cấp phát cho máy ảo Lua. Nếu GCS báo `"Scripting: out of memory"`, cần tăng tham số này và reboot. |
| **`SCR_VM_I_COUNT`** | `10000` *(mặc định)* | Giới hạn số chỉ thị (instructions) tối đa mỗi lần chạy callback để ngăn script bị vòng lặp vô hạn làm treo hệ thống. |
| **`SCR_USER1` .. `SCR_USER6`** | Số thực bất kỳ | 6 tham số có sẵn dành riêng cho người dùng đọc/ghi nhanh trong Lua mà không cần tạo bảng tham số mới. |
| **`SCR_DIR_DISABLE`** | `0` | Mặc định `0`: cho phép nạp cả script trong ROMFS và trong thư mục `scripts/`. |

### 2.2. Vị trí đặt file `.lua` và cách nạp lại nhanh
- **Trên Flight Controller thật**: Đặt file `.lua` vào thư mục **`APM/scripts/`** trên thẻ nhớ SD (hoặc upload bằng MAVFTP từ Mission Planner / QGC).
- **Trên SITL Linux**: Đặt file `.lua` vào thư mục **`scripts/` nằm ngay trong thư mục làm việc (working directory)** nơi bạn khởi chạy `sim_vehicle.py` hoặc binary `arducopter`!
- **Dấu hiệu Lua engine đã khởi động thành công**: Trên GCS / Console xuất hiện thông báo `STATUSTEXT`:
  ```text
  Lua: State memory usage: <used> + <peak>
  ```
- **Mẹo phát triển nhanh trên MAVProxy**: Sau khi sửa file `.lua` và lưu lại, không nhất thiết phải tắt SITL — chỉ cần gõ lệnh **`scripting restart`** trong MAVProxy để nạp lại toàn bộ Lua script ngay lập tức!

---

## 3. Mô hình Callback định kỳ & Các API ArduPilot Lua cốt lõi

### 3.1. Tại sao bắt buộc dùng Callback định kỳ (không dùng `while true`)?
Trong ArduPilot Lua, mỗi lần gọi hàm callback phải kết thúc thật nhanh (dưới giới hạn `SCR_VM_I_COUNT`) rồi trả về **cặp `(hàm_callback_tiếp_theo, thời_gian_trễ_ms)`**:

```lua
local function update()
    -- Thực hiện 1 bước kiểm tra / gửi lệnh (chạy rất nhanh, không lặp vô hạn)
    gcs:send_text(6, "Lua tick!")
    return update, 500  -- Hẹn ArduPilot gọi lại hàm update() sau 500 ms (tần số 2 Hz)
end

-- Lập lịch lần chạy đầu tiên sau 1000 ms kể từ khi nạp script
return update, 1000
```

### 3.2. Bảng các API ArduPilot Lua sử dụng trong Tuần 4

| Đối tượng | Hàm API chuẩn | Chức năng & Kiểu trả về |
| :--- | :--- | :--- |
| **`gcs`** | `gcs:send_text(severity, text)` | Gửi chuỗi thông báo `STATUSTEXT` về GCS/app Qt (`severity`: `6`=INFO, `5`=NOTICE, `4`=WARNING, `3`=ERROR). |
| **`arming`** | `arming:pre_arm_checks()` | Trả về `true` nếu toàn bộ chốt kiểm tra Pre-Arm (GPS, EKF, Fence...) đã đạt. |
| | `arming:arm()` | Thực hiện Arm động cơ (trả về `true` nếu lệnh thành công). |
| | `arming:is_armed()` | Trả về `true` nếu động cơ đang ở trạng thái `ARMED`. |
| **`vehicle`** | `vehicle:get_mode()` | Trả về mã số Flight Mode hiện tại (`0`=STABILIZE, `4`=GUIDED, `6`=RTL, `9`=LAND). |
| | `vehicle:set_mode(mode_num)` | Chuyển chế độ bay sang `mode_num` (trả về `true` nếu chuyển thành công). |
| | `vehicle:start_takeoff(alt_m)` | Cất cánh thẳng đứng trong `GUIDED` mode lên độ cao `alt_m` (mét). |
| | `vehicle:set_target_pos_NED(vec3, false, 0, false, 0, false, false)` | Gửi setpoint vị trí `Vector3f(x_North, y_East, z_Down)` trong hệ `LOCAL_NED` (so với EKF Origin). |
| | `vehicle:set_target_velocity_NED(vec3)` | Gửi setpoint vận tốc `Vector3f(vx, vy, vz)` (m/s) trong hệ NED. |
| **`ahrs`** | `ahrs:get_relative_position_NED_origin()` | Trả về `Vector3f(x, y, z)` so với gốc EKF Origin (hoặc `nil` nếu EKF chưa sẵn sàng). Độ cao là `-vec:z()`. |
| | `ahrs:get_relative_position_NED_home()` | Trả về `Vector3f(x, y, z)` so với điểm Home (hoặc `nil`). |
| **`param`** | `param:add_table(key, prefix, count)` | Đăng ký bảng tham số riêng của script (`key` từ `0..200`, ví dụ `74`, `prefix = "XB_"`). |
| | `param:add_param(key, idx, name, default)` | Thêm một tham số float mới (ví dụ `XB_ALT`, `XB_DIST`) có thể chỉnh sửa trực tiếp từ GCS/MAVLink/file `.parm`! |
| | `Parameter("XB_ALT"):get()` | Đọc giá trị hiện tại của tham số `XB_ALT`. |
| **`millis`** | `millis()` | Trả về thời gian hệ thống (ms) kiểu `uint32_t_ud` dùng để đo thời gian chờ (hold/timeout). |

---

## 4. Cách sửa tham số của Lua Script và xác nhận kết quả

Trong bài thực hành Tuần 4 (`scripts/xb_guided_demo.lua`), script đăng ký bảng tham số riêng tiền tố **`XB_`**:
- `XB_RUN` *(mặc định `1`)*: Bật/tắt chạy kịch bản tự động.
- `XB_ALT` *(mặc định `10.0` m)*: Độ cao cất cánh và bay hành trình.
- `XB_DIST` *(mặc định `15.0` m)*: Khoảng cách bay tiến về phía Bắc (`+X`) trong `GUIDED` trước khi quay về Home và hạ cánh.
- `XB_HOLD` *(mặc định `3.0` s)*: Thời gian dừng hover tại điểm đích.

Bạn có **3 cách** sửa tham số và chạy lại để xác nhận:
1. **Sửa giá trị mặc định trong file `.lua`** (hoặc trong file tham số `sitl_lua.parm`) rồi khởi chạy lại SITL (hoặc gõ `scripting restart` trong MAVProxy).
2. **Sửa trực tiếp từ MAVProxy/GCS**: `param set XB_ALT 16` và `param set XB_DIST 25`, sau đó `scripting restart`.
3. **Xác nhận bằng App C++/Qt (`qt_lua_monitor`)**: App Qt chỉ lắng nghe UDP `14551` (không gửi bất kỳ lệnh bay nào), tự động ghi lại toàn bộ `STATUSTEXT` từ Lua (`gcs:send_text`), trạng thái `HEARTBEAT` và đo **Độ cao cực đại (`Max Alt`)** cùng **Khoảng cách Bắc cực đại (`Max North X`)** từ telemetry `LOCAL_POSITION_NED` để chứng minh sự thay đổi của tham số đã tác động chính xác lên quỹ đạo bay của Drone!
