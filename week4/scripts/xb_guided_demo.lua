-- =============================================================================
-- Tuần 4 XB Dev: Script Lua tự chạy hành vi GUIDED trên ArduCopter SITL
-- Chức năng:
--   1. Đăng ký bảng tham số riêng tiền tố XB_ (XB_RUN, XB_ALT, XB_DIST, XB_HOLD)
--      và hỗ trợ ghi đè nhanh qua SCR_USER1 (Alt) / SCR_USER2 (Dist).
--   2. Dùng callback định kỳ (2 Hz = 500 ms) đọc trạng thái Pre-Arm, chế độ bay,
--      tọa độ & độ cao từ AHRS (LOCAL_NED) và gửi thông báo về GCS/app Qt.
--   3. Tự thực hiện trọn vẹn chu trình GUIDED ngay bên trong ArduCopter:
--      WAIT_PREARM -> SET_GUIDED -> ARM -> TAKEOFF(alt) -> FLY_NORTH(+dist)
--      -> HOLD(hold_s) -> RETURN_HOME(0,0) -> LAND -> DISARMED -> DONE
-- =============================================================================

local COPTER_MODE_GUIDED = 4
local COPTER_MODE_LAND   = 9
local MAV_SEV_INFO       = 6
local MAV_SEV_WARNING    = 4

-- 1. Đăng ký bảng tham số tùy chỉnh riêng cho script (Key = 74, tiền tố "XB_")
local PARAM_TABLE_KEY    = 74
local PARAM_TABLE_PREFIX = "XB_"

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 4), "[XB_LUA] Không thể tạo bảng tham số XB_")
assert(param:add_param(PARAM_TABLE_KEY, 1, "RUN",  1),    "[XB_LUA] Lỗi thêm XB_RUN")
assert(param:add_param(PARAM_TABLE_KEY, 2, "ALT",  10.0), "[XB_LUA] Lỗi thêm XB_ALT")
assert(param:add_param(PARAM_TABLE_KEY, 3, "DIST", 15.0), "[XB_LUA] Lỗi thêm XB_DIST")
assert(param:add_param(PARAM_TABLE_KEY, 4, "HOLD", 2.0),  "[XB_LUA] Lỗi thêm XB_HOLD")

local p_run   = Parameter("XB_RUN")
local p_alt   = Parameter("XB_ALT")
local p_dist  = Parameter("XB_DIST")
local p_hold  = Parameter("XB_HOLD")
local p_user1 = Parameter("SCR_USER1")
local p_user2 = Parameter("SCR_USER2")

-- Hàm lấy giá trị tham số hiệu lực (cho phép sửa qua XB_ALT/XB_DIST hoặc SCR_USER1/SCR_USER2)
local function get_active_alt()
    local u1 = p_user1:get()
    if u1 and u1 > 0.5 then
        return u1
    end
    return p_alt:get() or 10.0
end

local function get_active_dist()
    local u2 = p_user2:get()
    if u2 and u2 > 0.5 then
        return u2
    end
    return p_dist:get() or 15.0
end

local function get_active_hold()
    return p_hold:get() or 2.0
end

-- Trạng thái máy trạng thái (Finite State Machine)
local STAGE_WAIT_PREARM = 0
local STAGE_SET_GUIDED  = 1
local STAGE_ARM         = 2
local STAGE_TAKEOFF     = 3
local STAGE_FLY_NORTH   = 4
local STAGE_HOLD        = 5
local STAGE_RETURN_HOME = 6
local STAGE_LAND        = 7
local STAGE_DONE        = 8

local stage = STAGE_WAIT_PREARM
local tick_count = 0
local hold_start_ms = nil
local origin_x = 0.0
local origin_y = 0.0
local active_alt = 10.0
local active_dist = 15.0
local active_hold = 2.0
local takeoff_requested = false

-- Gửi thông báo khởi tạo về GCS (giữ <= 48 ký tự để không bị cắt đôi gói STATUSTEXT)
gcs:send_text(MAV_SEV_INFO, string.format(
    "[XB_LUA] Loaded! ALT=%.1fm DIST=%.1fm HOLD=%.1fs",
    get_active_alt(), get_active_dist(), get_active_hold()
))

-- Hàm tiện ích gửi setpoint vị trí LOCAL_NED bằng ArduPilot Lua API
local function send_pos_ned(x_north, y_east, alt_m)
    local target = Vector3f()
    target:x(x_north)
    target:y(y_east)
    target:z(-alt_m) -- Trục Z trong hệ NED hướng xuống (Down)
    return vehicle:set_target_pos_NED(target, false, 0, false, 0, false, false)
end

-- Callback định kỳ chạy ở 2 Hz (500 ms/lần)
local function update()
    tick_count = tick_count + 1

    if (p_run:get() or 0) < 0.5 then
        if tick_count % 10 == 0 then
            gcs:send_text(MAV_SEV_INFO, "[XB_LUA] Tạm dừng (XB_RUN=0)")
        end
        return update, 500
    end

    local ned = ahrs:get_relative_position_NED_origin()

    -- STAGE 0: Đợi hệ thống Pre-Arm & EKF sẵn sàng
    if stage == STAGE_WAIT_PREARM then
        if arming:pre_arm_checks() and ned ~= nil then
            active_alt  = get_active_alt()
            active_dist = get_active_dist()
            active_hold = get_active_hold()
            gcs:send_text(MAV_SEV_INFO, string.format(
                "[XB_LUA] PreArm OK! ALT=%.1fm DIST=%.1fm HOLD=%.1fs",
                active_alt, active_dist, active_hold
            ))
            stage = STAGE_SET_GUIDED
        elseif tick_count % 8 == 0 then
            gcs:send_text(MAV_SEV_INFO, "[XB_LUA] Dang cho PreArm & EKF...")
        end

    -- STAGE 1: Chuyển sang chế độ GUIDED
    elseif stage == STAGE_SET_GUIDED then
        if vehicle:get_mode() == COPTER_MODE_GUIDED then
            gcs:send_text(MAV_SEV_INFO, "[XB_LUA] Da chuyen sang mode GUIDED")
            stage = STAGE_ARM
        else
            vehicle:set_mode(COPTER_MODE_GUIDED)
        end

    -- STAGE 2: Arm động cơ
    elseif stage == STAGE_ARM then
        if arming:is_armed() then
            gcs:send_text(MAV_SEV_INFO, "[XB_LUA] Dong co da ARMED!")
            takeoff_requested = false
            stage = STAGE_TAKEOFF
        else
            if not arming:arm() and tick_count % 4 == 0 then
                gcs:send_text(MAV_SEV_WARNING, "[XB_LUA] Thu Arm lai...")
            end
        end

    -- STAGE 3: Cất cánh lên độ cao active_alt
    elseif stage == STAGE_TAKEOFF then
        if not arming:is_armed() then
            gcs:send_text(MAV_SEV_WARNING, "[XB_LUA] Bi Disarm khi chua cat canh, thu lai tu dau")
            stage = STAGE_SET_GUIDED
            return update, 500
        end
        if not takeoff_requested then
            if vehicle:start_takeoff(active_alt) then
                takeoff_requested = true
                gcs:send_text(MAV_SEV_INFO, string.format("[XB_LUA] Gui lenh Takeoff %.1fm", active_alt))
            end
        elseif ned ~= nil then
            local alt = -ned:z()
            if tick_count % 4 == 0 then
                gcs:send_text(MAV_SEV_INFO, string.format("[XB_LUA] Takeoff Alt=%.2fm / %.1fm", alt, active_alt))
            end
            if alt >= (active_alt - 0.5) then
                origin_x = ned:x()
                origin_y = ned:y()
                gcs:send_text(MAV_SEV_INFO, string.format(
                    "[XB_LUA] Alt=%.2fm -> FlyNorth +%.1fm", alt, active_dist
                ))
                stage = STAGE_FLY_NORTH
            end
        end

    -- STAGE 4: Bay tiến về phía Bắc (+active_dist) trong GUIDED
    elseif stage == STAGE_FLY_NORTH then
        local tx = origin_x + active_dist
        local ty = origin_y
        send_pos_ned(tx, ty, active_alt)

        if ned ~= nil then
            local dx = tx - ned:x()
            local dy = ty - ned:y()
            local dz = (-active_alt) - ned:z()
            local dist3d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if tick_count % 4 == 0 then
                gcs:send_text(MAV_SEV_INFO, string.format(
                    "[XB_LUA] FlyNorth X=%.2fm, Alt=%.2fm, Err=%.2fm", ned:x(), -ned:z(), dist3d
                ))
            end
            if dist3d <= 1.0 then
                hold_start_ms = millis()
                gcs:send_text(MAV_SEV_INFO, string.format(
                    "[XB_LUA] Reached North X=%.2fm -> Hold %.1fs",
                    ned:x(), active_hold
                ))
                stage = STAGE_HOLD
            end
        end

    -- STAGE 5: Giữ vị trí (Hover) trong active_hold giây
    elseif stage == STAGE_HOLD then
        send_pos_ned(origin_x + active_dist, origin_y, active_alt)
        if hold_start_ms ~= nil and (millis() - hold_start_ms):tofloat() >= (active_hold * 1000.0) then
            gcs:send_text(MAV_SEV_INFO, "[XB_LUA] Hold done -> Return Home (0, 0)")
            stage = STAGE_RETURN_HOME
        end

    -- STAGE 6: Quay về điểm xuất phát (origin_x, origin_y)
    elseif stage == STAGE_RETURN_HOME then
        send_pos_ned(origin_x, origin_y, active_alt)
        if ned ~= nil then
            local dx = origin_x - ned:x()
            local dy = origin_y - ned:y()
            local dz = (-active_alt) - ned:z()
            local dist3d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if tick_count % 4 == 0 then
                gcs:send_text(MAV_SEV_INFO, string.format(
                    "[XB_LUA] Home X=%.2fm Alt=%.2fm Err=%.2fm", ned:x(), -ned:z(), dist3d
                ))
            end
            if dist3d <= 1.0 then
                gcs:send_text(MAV_SEV_INFO, string.format(
                    "[XB_LUA] Home OK (X=%.2fm) -> Mode LAND", ned:x()
                ))
                vehicle:set_mode(COPTER_MODE_LAND)
                stage = STAGE_LAND
            end
        end

    -- STAGE 7: Chờ hạ cánh và tự động Disarm
    elseif stage == STAGE_LAND then
        if vehicle:get_mode() ~= COPTER_MODE_LAND then
            vehicle:set_mode(COPTER_MODE_LAND)
        end
        if ned ~= nil then
            local alt = -ned:z()
            if tick_count % 6 == 0 then
                gcs:send_text(MAV_SEV_INFO, string.format(
                    "[XB_LUA] Landing Alt=%.2fm Armed=%s", alt, tostring(arming:is_armed())
                ))
            end
            if (not arming:is_armed()) and alt <= 0.5 then
                gcs:send_text(MAV_SEV_INFO, string.format(
                    "[XB_LUA] MISSION COMPLETE! Alt=%.1fm Dist=%.1fm",
                    active_alt, active_dist
                ))
                stage = STAGE_DONE
                return -- Trả về 0 giá trị để dừng lịch chạy sạch, không báo lỗi bad result count
            end
        end
    end

    return update, 500
end

return update, 1000
