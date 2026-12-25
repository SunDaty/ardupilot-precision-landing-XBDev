#!/usr/bin/env bash
set -euo pipefail

# =============================================================================
# Phương án A: Precision Landing + Căn hướng Yaw vòng kín trong Gazebo Sim 8
# Dùng camera ảo dưới bụng drone + ArduCopter SITL (--model JSON) + YawAlignHelper.
# =============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"

APP_DIR="$WEEK7_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/wing_vision_app"
LOG_DIR="$WEEK7_ROOT/logs"
WORLD_FILE="$WEEK6_ROOT/worlds/precision_landing_world.sdf"
CFG_YAML="$WEEK7_ROOT/config/camera_and_tag.yaml"
PARM_BASE="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm"
PARM_GZ="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm"
PARM_PLND="$WEEK6_ROOT/config/sitl_plnd_gazebo.parm"
START_LOC="-35.363262,149.165237,584,0"
CASE_NAME="method_a_precland_yaw"

EXTRA_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --save) EXTRA_ARGS+=(--save); shift ;;
    -h|--help)
      echo "Cách dùng (Phương án A — Precision Landing + căn Yaw vòng kín trong Gazebo):"
      echo "  $0 [--save]"
      exit 0
      ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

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

echo "[METHOD A] Khởi chạy Gazebo Sim 8 + ArduCopter SITL + Precision Landing (align-yaw)..."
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
  --A \
  --source gazebo \
  --vision-config "$CFG_YAML" \
  "${EXTRA_ARGS[@]}"
