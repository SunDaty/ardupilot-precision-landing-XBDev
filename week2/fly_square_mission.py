#!/usr/bin/env python3
"""
Tuần 2 — Điều khiển ArduCopter SITL bằng Python (pymavlink)
Chu trình tự động:
  1. Kết nối UDP & nhận HEARTBEAT từ Autopilot
  2. Đợi hệ thống EKF & GPS 3D Fix sẵn sàng
  3. Chuyển chế độ GUIDED (xác nhận qua HEARTBEAT)
  4. Arm động cơ (xác nhận qua COMMAND_ACK & HEARTBEAT)
  5. Gửi lệnh Takeoff lên độ cao mục tiêu (xác nhận độ cao qua Telemetry)
  6. Lần lượt gửi setpoint vị trí (SET_POSITION_TARGET_LOCAL_NED) qua 4 góc hình vuông
     và quay về điểm xuất phát (xác nhận khoảng cách thực tế qua LOCAL_POSITION_NED từng chặng)
  7. Chuyển chế độ LAND, theo dõi hạ cánh chạm đất và tự động Disarm
  8. Giám sát liên tục HEARTBEAT và thời gian chờ từng chặng (Stage Timeout)
"""

import argparse
import logging
import math
import os
import sys
import time
from typing import Optional, Tuple

from pymavlink import mavutil

# Mặt nạ type_mask chuẩn theo tài liệu ArduPilot (Copter Commands in Guided Mode):
# 0b110111111000 = 0x0DF8 = 3576 (Chỉ sử dụng Position X, Y, Z; bỏ qua Velocity, Accel, Yaw, YawRate)
TYPEMASK_POS_ONLY = 0x0DF8


class HeartbeatLostError(RuntimeError):
    """Ngoại lệ khi mất tín hiệu HEARTBEAT từ Autopilot quá ngưỡng cho phép."""


class StageTimeoutError(RuntimeError):
    """Ngoại lệ khi một chặng bay/điều khiển vượt quá thời gian chờ tối đa."""


def setup_logger(log_file: str) -> logging.Logger:
    os.makedirs(os.path.dirname(os.path.abspath(log_file)), exist_ok=True)
    logger = logging.getLogger("XBDev_Week2")
    logger.setLevel(logging.INFO)
    logger.handlers.clear()

    fmt = logging.Formatter("[%(asctime)s] [%(levelname)s] %(message)s", datefmt="%Y-%m-%d %H:%M:%S")

    ch = logging.StreamHandler(sys.stdout)
    ch.setFormatter(fmt)
    logger.addHandler(ch)

    fh = logging.FileHandler(log_file, mode="w", encoding="utf-8")
    fh.setFormatter(fmt)
    logger.addHandler(fh)
    return logger


class CopterOffboardController:
    def __init__(
        self,
        connection_str: str,
        logger: logging.Logger,
        heartbeat_timeout: float = 5.0,
    ) -> None:
        self.connection_str = connection_str
        self.log = logger
        self.heartbeat_timeout = heartbeat_timeout

        self.master: Optional[mavutil.mavfile] = None
        self.boot_time = time.time()
        self.last_heartbeat_time: float = 0.0

        # Trạng thái telemetry mới nhất
        self.current_mode_id: Optional[int] = None
        self.current_mode_name: str = "UNKNOWN"
        self.is_armed: bool = False
        self.gps_fix_type: int = 0
        self.gps_satellites: int = 0
        self.ekf_pos_horiz_abs: bool = False

        # Tọa độ LOCAL_POSITION_NED (x: North, y: East, z: Down)
        self.local_x: Optional[float] = None
        self.local_y: Optional[float] = None
        self.local_z: Optional[float] = None
        self.local_vx: float = 0.0
        self.local_vy: float = 0.0
        self.local_vz: float = 0.0

        # Độ cao tương đối từ GLOBAL_POSITION_INT (m)
        self.global_rel_alt: Optional[float] = None
        self.mode_id_to_name = {}

    def connect_and_wait_heartbeat(self, connect_timeout: float = 30.0) -> None:
        self.log.info(f"[CHẶNG 0] Đang mở kết nối MAVLink tại: {self.connection_str}")
        self.master = mavutil.mavlink_connection(self.connection_str)

        start = time.time()
        while time.time() - start < connect_timeout:
            msg = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if msg is None:
                continue
            # Bỏ qua HEARTBEAT phát ra từ GCS (MAVProxy)
            if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                continue

            self.master.target_system = msg.get_srcSystem()
            self.master.target_component = msg.get_srcComponent()
            self.last_heartbeat_time = time.time()

            # Tạo bảng ánh xạ mode
            mode_map = self.master.mode_mapping() or {}
            self.mode_id_to_name = {v: k for k, v in mode_map.items()}
            self._handle_heartbeat(msg)

            self.log.info(
                f"[CHẶNG 0] Đã nhận HEARTBEAT từ Autopilot! "
                f"(sys_id={self.master.target_system}, comp_id={self.master.target_component}, "
                f"mode={self.current_mode_name}, armed={self.is_armed})"
            )
            self._request_telemetry_streams()
            return

        raise StageTimeoutError(
            f"Quá thời gian chờ ({connect_timeout:.1f}s) mà không nhận được HEARTBEAT từ SITL tại {self.connection_str}"
        )

    def _request_telemetry_streams(self) -> None:
        assert self.master is not None
        # Yêu cầu SITL gửi tất cả các nhóm dữ liệu ở tần số 10 Hz
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            10,
            1,
        )
        # Đặt chu kỳ cụ thể cho LOCAL_POSITION_NED (32) và GLOBAL_POSITION_INT (33): 100_000 us = 10 Hz
        for msg_id in (
            mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
            mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
            mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT,
        ):
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                100000,
                0,
                0,
                0,
                0,
                0,
            )

    def _handle_heartbeat(self, msg) -> None:
        self.last_heartbeat_time = time.time()
        self.current_mode_id = msg.custom_mode
        self.current_mode_name = self.mode_id_to_name.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
        self.is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def poll_telemetry(self, timeout: float = 0.2) -> None:
        """Đọc tất cả các gói tin MAVLink đang chờ và kiểm tra timeout của HEARTBEAT."""
        assert self.master is not None
        end_wait = time.time() + timeout
        while True:
            remaining = max(0.0, end_wait - time.time())
            msg = self.master.recv_match(blocking=(remaining > 0), timeout=remaining)
            if msg is None:
                break

            mtype = msg.get_type()
            if mtype == "HEARTBEAT":
                if msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                    self._handle_heartbeat(msg)
            elif mtype == "LOCAL_POSITION_NED":
                self.local_x = float(msg.x)
                self.local_y = float(msg.y)
                self.local_z = float(msg.z)
                self.local_vx = float(msg.vx)
                self.local_vy = float(msg.vy)
                self.local_vz = float(msg.vz)
            elif mtype == "GLOBAL_POSITION_INT":
                self.global_rel_alt = float(msg.relative_alt) / 1000.0
            elif mtype == "GPS_RAW_INT":
                self.gps_fix_type = int(msg.fix_type)
                self.gps_satellites = int(msg.satellites_visible)
            elif mtype == "EKF_STATUS_REPORT":
                # Cờ EKF_POS_HORIZ_ABS = 16 (0x10) hoặc EKF_CONST_POS_MODE
                flags = int(msg.flags)
                self.ekf_pos_horiz_abs = bool(flags & 0x10)
            elif mtype == "STATUSTEXT":
                text = getattr(msg, "text", "")
                if text:
                    self.log.info(f"[SITL STATUSTEXT] {text}")

        # Kiểm tra mất HEARTBEAT
        if self.last_heartbeat_time > 0 and (time.time() - self.last_heartbeat_time) > self.heartbeat_timeout:
            elapsed = time.time() - self.last_heartbeat_time
            raise HeartbeatLostError(
                f"Mất kết nối HEARTBEAT từ Autopilot quá {elapsed:.2f}s (ngưỡng tối đa: {self.heartbeat_timeout:.1f}s)!"
            )

    @property
    def current_altitude_m(self) -> float:
        """Độ cao hiện tại so với điểm xuất phát (m), ưu tiên LOCAL_POSITION_NED (-z)."""
        if self.local_z is not None:
            return -self.local_z
        if self.global_rel_alt is not None:
            return self.global_rel_alt
        return 0.0

    def wait_for_prearm_ready(self, stage_timeout: float = 60.0) -> None:
        self.log.info("[CHẶNG 1] Đang chờ GPS 3D Fix và EKF khởi tạo gốc tọa độ LOCAL_POSITION_NED...")
        start = time.time()
        last_log = 0.0
        while time.time() - start < stage_timeout:
            self.poll_telemetry(0.2)
            if (
                self.gps_fix_type >= 3
                and self.local_x is not None
                and self.local_y is not None
                and self.local_z is not None
                and self.ekf_pos_horiz_abs
            ):
                self.log.info(
                    f"[CHẶNG 1] Telemetry xác nhận EKF & GPS sẵn sàng! "
                    f"(GPS fix={self.gps_fix_type}, sats={self.gps_satellites}, "
                    f"LOCAL_NED=({self.local_x:.2f}, {self.local_y:.2f}, {self.local_z:.2f}))"
                )
                return

            if time.time() - last_log >= 3.0:
                self.log.info(
                    f"  ... đang chờ EKF/GPS (fix_type={self.gps_fix_type}, "
                    f"ekf_horiz={self.ekf_pos_horiz_abs}, local_ned_ok={self.local_x is not None})"
                )
                last_log = time.time()

        raise StageTimeoutError(
            f"[CHẶNG 1] Quá thời gian chờ ({stage_timeout:.1f}s) mà GPS/EKF vẫn chưa sẵn sàng!"
        )

    def set_mode_and_confirm(self, mode_name: str, stage_timeout: float = 15.0) -> None:
        assert self.master is not None
        mode_map = self.master.mode_mapping()
        if mode_name not in mode_map:
            raise ValueError(f"Mode '{mode_name}' không tồn tại trong bảng mode: {list(mode_map.keys())}")
        target_id = mode_map[mode_name]

        self.log.info(f"[CHUYỂN MODE] Gửi lệnh chuyển sang mode '{mode_name}' (mode_id={target_id})...")
        start = time.time()
        last_send = 0.0
        while time.time() - start < stage_timeout:
            if time.time() - last_send >= 1.5:
                self.master.mav.set_mode_send(
                    self.master.target_system,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    target_id,
                )
                last_send = time.time()

            self.poll_telemetry(0.2)
            if self.current_mode_id == target_id:
                self.log.info(f"[CHUYỂN MODE] Telemetry HEARTBEAT xác nhận đã ở mode '{self.current_mode_name}'.")
                return

        raise StageTimeoutError(
            f"Quá thời gian chờ ({stage_timeout:.1f}s) khi chuyển sang mode '{mode_name}' (hiện tại: {self.current_mode_name})"
        )

    def arm_and_confirm(self, stage_timeout: float = 30.0) -> None:
        assert self.master is not None
        self.log.info("[CHẶNG 2] Gửi lệnh ARM động cơ (MAV_CMD_COMPONENT_ARM_DISARM)...")
        start = time.time()
        last_send = 0.0
        while time.time() - start < stage_timeout:
            if time.time() - last_send >= 2.0:
                self.master.mav.command_long_send(
                    self.master.target_system,
                    self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    1,  # param1: 1 = Arm
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
                last_send = time.time()

            self.poll_telemetry(0.2)
            if self.is_armed:
                self.log.info("[CHẶNG 2] Telemetry HEARTBEAT xác nhận động cơ đã ARMED thành công!")
                return

        raise StageTimeoutError(f"[CHẶNG 2] Quá thời gian chờ ({stage_timeout:.1f}s) mà động cơ vẫn chưa ARMED!")

    def takeoff_and_confirm(
        self,
        target_alt_m: float,
        alt_tolerance_m: float = 0.5,
        stage_timeout: float = 45.0,
    ) -> Tuple[float, float]:
        assert self.master is not None
        self.log.info(
            f"[CHẶNG 3] Gửi lệnh TAKEOFF (MAV_CMD_NAV_TAKEOFF) lên độ cao {target_alt_m:.1f} m "
            f"(ngay trong giới hạn DISARM_DELAY 10s)..."
        )
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            target_alt_m,
        )

        start = time.time()
        last_log = 0.0
        while time.time() - start < stage_timeout:
            self.poll_telemetry(0.2)
            alt = self.current_altitude_m

            if time.time() - last_log >= 2.0:
                self.log.info(f"  [TELEMETRY TAKEOFF] Độ cao hiện tại: {alt:.2f} m / {target_alt_m:.2f} m")
                last_log = time.time()

            if alt >= (target_alt_m - alt_tolerance_m):
                x0 = self.local_x if self.local_x is not None else 0.0
                y0 = self.local_y if self.local_y is not None else 0.0
                self.log.info(
                    f"[CHẶNG 3] Telemetry xác nhận đã hoàn thành TAKEOFF! "
                    f"(Alt={alt:.2f} m, gốc tọa độ bay LOCAL_NED=({x0:.2f}, {y0:.2f}))"
                )
                return x0, y0

        raise StageTimeoutError(
            f"[CHẶNG 3] Quá thời gian chờ ({stage_timeout:.1f}s) khi cất cánh lên {target_alt_m:.1f} m "
            f"(độ cao đạt được: {self.current_altitude_m:.2f} m)"
        )

    def send_local_ned_position(self, x_north: float, y_east: float, z_down: float) -> None:
        assert self.master is not None
        time_boot_ms = int((time.time() - self.boot_time) * 1000) & 0xFFFFFFFF
        self.master.mav.set_position_target_local_ned_send(
            time_boot_ms,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,  # Frame 1: North, East, Down tính từ EKF Origin
            TYPEMASK_POS_ONLY,                    # 0x0DF8 (3576): Chỉ dùng vị trí x, y, z
            x_north,
            y_east,
            z_down,
            0.0,
            0.0,
            0.0,  # vx, vy, vz (bị bỏ qua bởi type_mask)
            0.0,
            0.0,
            0.0,  # afx, afy, afz (bị bỏ qua)
            0.0,
            0.0,  # yaw, yaw_rate (bị bỏ qua)
        )

    def fly_to_local_ned_and_confirm(
        self,
        stage_label: str,
        target_x: float,
        target_y: float,
        target_alt_m: float,
        pos_tolerance_m: float = 1.0,
        stage_timeout: float = 60.0,
    ) -> None:
        target_z = -abs(target_alt_m)  # Trục Z trong hệ NED hướng xuống (Down)
        self.log.info(
            f"[{stage_label}] Gửi setpoint SET_POSITION_TARGET_LOCAL_NED -> "
            f"North(X)={target_x:.2f} m, East(Y)={target_y:.2f} m, Down(Z)={target_z:.2f} m (Alt={target_alt_m:.1f} m)"
        )

        start = time.time()
        last_send = 0.0
        last_log = 0.0

        while time.time() - start < stage_timeout:
            # Gửi duy trì setpoint ở tần số 2 Hz để GCS cập nhật target và đảm bảo gói tin UDP không bị rơi
            if time.time() - last_send >= 0.5:
                self.send_local_ned_position(target_x, target_y, target_z)
                last_send = time.time()

            self.poll_telemetry(0.2)
            if self.local_x is None or self.local_y is None or self.local_z is None:
                continue

            dx = target_x - self.local_x
            dy = target_y - self.local_y
            dz = target_z - self.local_z
            dist_xy = math.hypot(dx, dy)
            dist_3d = math.sqrt(dx * dx + dy * dy + dz * dz)
            speed_xy = math.hypot(self.local_vx, self.local_vy)

            if time.time() - last_log >= 2.0:
                self.log.info(
                    f"  [TELEMETRY {stage_label}] Pos=({self.local_x:.2f}, {self.local_y:.2f}, Alt={-self.local_z:.2f} m) | "
                    f"Sai số ngang={dist_xy:.2f} m, 3D={dist_3d:.2f} m | Vận tốc ngang={speed_xy:.2f} m/s"
                )
                last_log = time.time()

            if dist_3d <= pos_tolerance_m and speed_xy <= 0.8:
                self.log.info(
                    f"[{stage_label}] Telemetry xác nhận ĐÃ ĐẾN ĐÍCH! "
                    f"(Thực tế: X={self.local_x:.2f} m, Y={self.local_y:.2f} m, Alt={-self.local_z:.2f} m | "
                    f"Sai số 3D={dist_3d:.2f} m <= {pos_tolerance_m:.2f} m)"
                )
                return

        raise StageTimeoutError(
            f"[{stage_label}] Quá thời gian chờ ({stage_timeout:.1f}s) khi bay tới ({target_x:.1f}, {target_y:.1f}, {target_z:.1f})!"
        )

    def land_and_confirm_disarm(self, stage_timeout: float = 90.0) -> None:
        self.log.info("[CHẶNG CUỐI - LAND] Chuyển sang chế độ LAND để hạ cánh tại điểm xuất phát...")
        self.set_mode_and_confirm("LAND", stage_timeout=15.0)

        start = time.time()
        last_log = 0.0
        while time.time() - start < stage_timeout:
            self.poll_telemetry(0.2)
            alt = self.current_altitude_m

            if time.time() - last_log >= 2.0:
                self.log.info(f"  [TELEMETRY LAND] Độ cao hiện tại: {alt:.2f} m | Armed: {self.is_armed}")
                last_log = time.time()

            if not self.is_armed and alt <= 0.5:
                self.log.info(
                    f"[CHẶNG CUỐI - LAND] Telemetry xác nhận Copter đã CHẠM ĐẤT (Alt={alt:.2f} m) và TỰ ĐỘNG DISARMED!"
                )
                return

        raise StageTimeoutError(
            f"[CHẶNG CUỐI - LAND] Quá thời gian chờ ({stage_timeout:.1f}s) khi chờ hạ cánh và disarm "
            f"(Alt={self.current_altitude_m:.2f} m, Armed={self.is_armed})"
        )


def parse_args() -> argparse.Namespace:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    default_log = os.path.join(script_dir, "logs", "flight_square_sample.log")

    parser = argparse.ArgumentParser(
        description="Tuần 2 XB Dev: Điều khiển ArduCopter SITL bay hình vuông bằng Python (pymavlink)"
    )
    parser.add_argument(
        "--connect",
        default="udpin:127.0.0.1:14551",
        help="Chuỗi kết nối MAVLink (mặc định: udpin:127.0.0.1:14551)",
    )
    parser.add_argument(
        "--altitude",
        type=float,
        default=10.0,
        help="Độ cao cất cánh và bay hình vuông (m, mặc định: 10.0)",
    )
    parser.add_argument(
        "--side",
        type=float,
        default=20.0,
        help="Chiều dài cạnh hình vuông (m, mặc định: 20.0)",
    )
    parser.add_argument(
        "--tolerance",
        type=float,
        default=1.0,
        help="Ngưỡng sai số xác nhận đã tới từng góc hình vuông (m, mặc định: 1.0)",
    )
    parser.add_argument(
        "--heartbeat-timeout",
        type=float,
        default=5.0,
        help="Thời gian tối đa cho phép mất HEARTBEAT trước khi báo lỗi (giây, mặc định: 5.0)",
    )
    parser.add_argument(
        "--stage-timeout",
        type=float,
        default=60.0,
        help="Thời gian tối đa cho mỗi chặng bay trước khi báo lỗi timeout (giây, mặc định: 60.0)",
    )
    parser.add_argument(
        "--log-file",
        default=default_log,
        help=f"Đường dẫn file log đầu ra (mặc định: {default_log})",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    logger = setup_logger(args.log_file)

    logger.info("======================================================================")
    logger.info(" BẮT ĐẦU KỊCH BẢN TUẦN 2: ĐIỀU KHIỂN SITL BAY HÌNH VUÔNG BẰNG PYTHON")
    logger.info(
        f" Cấu hình: connect={args.connect} | altitude={args.altitude:.1f}m | "
        f"side={args.side:.1f}m | tolerance={args.tolerance:.2f}m | "
        f"hb_timeout={args.heartbeat_timeout:.1f}s | stage_timeout={args.stage_timeout:.1f}s"
    )
    logger.info("======================================================================")

    controller = CopterOffboardController(
        connection_str=args.connect,
        logger=logger,
        heartbeat_timeout=args.heartbeat_timeout,
    )

    mission_start = time.time()
    try:
        # 1. Nhận HEARTBEAT
        controller.connect_and_wait_heartbeat(connect_timeout=30.0)

        # 2. Đợi EKF và GPS 3D Fix sẵn sàng
        controller.wait_for_prearm_ready(stage_timeout=args.stage_timeout)

        # 3. Chuyển sang GUIDED mode
        controller.set_mode_and_confirm("GUIDED", stage_timeout=15.0)

        # 4. Arm động cơ
        controller.arm_and_confirm(stage_timeout=30.0)

        # 5. Cất cánh lên độ cao mục tiêu
        x0, y0 = controller.takeoff_and_confirm(
            target_alt_m=args.altitude,
            alt_tolerance_m=0.5,
            stage_timeout=args.stage_timeout,
        )

        # 6. Định nghĩa 4 góc của hình vuông cạnh L (m) tính từ điểm cất cánh (x0, y0)
        L = args.side
        waypoints = [
            ("CHẶNG 4.1 - GÓC 1 (BẮC / +X)", x0 + L, y0),
            ("CHẶNG 4.2 - GÓC 2 (ĐÔNG BẮC / +X,+Y)", x0 + L, y0 + L),
            ("CHẶNG 4.3 - GÓC 3 (ĐÔNG / +Y)", x0, y0 + L),
            ("CHẶNG 4.4 - GÓC 4 / ĐIỂM XUẤT PHÁT (HOME)", x0, y0),
        ]

        for label, wx, wy in waypoints:
            controller.fly_to_local_ned_and_confirm(
                stage_label=label,
                target_x=wx,
                target_y=wy,
                target_alt_m=args.altitude,
                pos_tolerance_m=args.tolerance,
                stage_timeout=args.stage_timeout,
            )

        # 7. Chuyển sang LAND mode và chờ hạ cánh + tự động disarm
        controller.land_and_confirm_disarm(stage_timeout=max(args.stage_timeout, 75.0))

        total_time = time.time() - mission_start
        logger.info("======================================================================")
        logger.info(
            f" HOÀN THÀNH XUẤT SẮC CHU TRÌNH TUẦN 2! Tổng thời gian thực hiện: {total_time:.1f} giây."
        )
        logger.info(f" File log đã được lưu tại: {args.log_file}")
        logger.info("======================================================================")
        return 0

    except (HeartbeatLostError, StageTimeoutError) as err:
        logger.error("======================================================================")
        logger.error(f" [LỖI KỊCH BẢN / TIMEOUT] {err}")
        logger.error("======================================================================")
        return 1
    except KeyboardInterrupt:
        logger.warning("Người dùng dừng script (KeyboardInterrupt).")
        return 130
    except Exception as exc:
        logger.exception(f"Lỗi không xác định trong quá trình bay: {exc}")
        return 2


if __name__ == "__main__":
    sys.exit(main())
