#!/usr/bin/env bash
set -euo pipefail

# =============================================================================
# Phương án B1: Webcam Position Mirroring (Digital Twin) -> Drone trong Gazebo
# Hiển thị GHÉP 2 KHUNG HÌNH CẠNH NHAU trong 1 cửa sổ:
#   - Trái: Webcam thật nhận diện ArUco Tag + tư thế 4-DoF
#   - Phải: Camera bụng drone trong Gazebo (/downward_camera/image) nhìn xuống đất
# =============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"
source "$SCRIPT_DIR/lib_camera_select.sh"

APP_DIR="$WEEK7_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/wing_vision_app"
LOG_DIR="$WEEK7_ROOT/logs"
WORLD_FILE="$WEEK6_ROOT/worlds/precision_landing_world.sdf"
PARM_BASE="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm"
PARM_GZ="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm"
PARM_PLND="$WEEK6_ROOT/config/sitl_plnd_gazebo.parm"
START_LOC="-35.363262,149.165237,584,0"
CASE_NAME="method_b1_webcam_mirror"

CAM=""
CALIB_PATH=""
DICT="aruco_4x4_50"
TARGET_ID="10"
MARKER_SIZE="0.12"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --cam) CAM="$2"; shift 2 ;;
    --calib) CALIB_PATH="$2"; shift 2 ;;
    --dict) DICT="$2"; shift 2 ;;
    --target-id) TARGET_ID="$2"; shift 2 ;;
    --marker-size) MARKER_SIZE="$2"; shift 2 ;;
    --refine) EXTRA_ARGS+=(--refine "$2"); shift 2 ;;
    --mirror-preview) EXTRA_ARGS+=(--mirror-preview); shift ;;
    --save) EXTRA_ARGS+=(--save); shift ;;
    -h|--help)
      cat <<EOF
Cách dùng (Phương án B1 — Mirror 2 khung hình cạnh nhau, tỉ lệ cố định trong code):
  $0 [options]

Khi có >= 2 camera, tự hiện menu chọn số và nạp YAML theo tên model camera.
Luôn mở Gazebo 3D + 1 cửa sổ ghép cạnh nhau (Webcam ArUco | Camera bụng Drone Gazebo).

Tùy chọn:
  --dict aruco_4x4_50        (aruco_4x4_50 | aruco_6x6_50 | apriltag_36h11)
  --target-id 10
  --marker-size 0.12
  --refine <auto>            (none | subpix | contour | apriltag)
  --mirror-preview           (chỉ lật preview webcam, không lật trước solvePnP)
  --save                     (ghi lại cửa sổ ghép thành video .avi trong week7/logs/)

Phím tắt trong cửa sổ OpenCV:
  H     : Đưa drone về Home Hover (0, 0, 3.0m, Yaw=0)
  Q/ESC : Thoát sạch và dừng Gazebo/SITL
EOF
      exit 0
      ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

select_webcam_and_yaml "$CAM" "$CALIB_PATH" "use"
CAM="$SELECTED_CAM_INDEX"
CALIB_PATH="$SELECTED_CALIB_YAML"

mkdir -p "$LOG_DIR"
cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" --target wing_vision_app -j"$(nproc)" >/dev/null

stop_sim_stack() {
  pkill -TERM -f "[g]z sim" 2>/dev/null || true
  pkill -TERM -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
  pkill -KILL -f "[g]z sim" 2>/dev/null || true
  pkill -KILL -f "[a]rducopter.*--model JSON" 2>/dev/null || true
}

GZ_PID=""
SITL_PID=""
cleanup() {
  if [[ -n "${SITL_PID:-}" ]]; then
    kill -TERM "$SITL_PID" 2>/dev/null || true
  fi
  if [[ -n "${GZ_PID:-}" ]]; then
    kill -TERM -- -"$GZ_PID" 2>/dev/null || true
  fi
  sleep 1
  if [[ -n "${SITL_PID:-}" ]]; then
    kill -KILL "$SITL_PID" 2>/dev/null || true
    wait "$SITL_PID" 2>/dev/null || true
  fi
  if [[ -n "${GZ_PID:-}" ]]; then
    kill -KILL -- -"$GZ_PID" 2>/dev/null || true
    wait "$GZ_PID" 2>/dev/null || true
  fi
  stop_sim_stack
}
trap cleanup INT TERM EXIT

stop_sim_stack

WORK_DIR="$LOG_DIR/sitl_work_${CASE_NAME}"
rm -rf "$WORK_DIR"
mkdir -p "$WORK_DIR"

echo "[METHOD B1] Khởi chạy Gazebo Sim 8 + ArduCopter SITL + Mirror (Webcam ArUco | Camera bụng Drone)..."
setsid gz sim -r -v3 "$WORLD_FILE" >"$LOG_DIR/gz_${CASE_NAME}.log" 2>&1 &
GZ_PID=$!
sleep 4

(
  cd "$WORK_DIR"
  exec "$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
    -I0 \
    --model JSON \
    --home "$START_LOC" \
    --defaults "$PARM_BASE,$PARM_GZ,$PARM_PLND" \
    --serial0 "udpclient:127.0.0.1:14551"
) >"$LOG_DIR/sitl_${CASE_NAME}.log" 2>&1 &
SITL_PID=$!

"$BIN_PATH" \
  --B \
  --source webcam \
  --cam "$CAM" \
  --calib "$CALIB_PATH" \
  --dict "$DICT" \
  --target-id "$TARGET_ID" \
  --marker-size "$MARKER_SIZE" \
  --mount front_webcam \
  "${EXTRA_ARGS[@]}"
