#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"

APP_DIR="$WEEK5_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/week5_precland_app"
PARM_BASE="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm"
PARM_GZ="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm"
PARM_FILE="$WEEK5_ROOT/config/sitl_plnd_mavlink.parm"
PARM_GZ_OVR="$WEEK5_ROOT/config/sitl_gazebo_nocam.parm"
WORLD_FILE="$WEEK5_ROOT/worlds/week5_synthetic_world.sdf"
LOG_DIR="$WEEK5_ROOT/logs"
CSV_FILE="$LOG_DIR/week5_summary.csv"
GZ_CSV_FILE="$LOG_DIR/week5_gazebo_runs.csv"
START_LOC="-35.363262,149.165237,584,353"
GZ_START_LOC="-35.363262,149.165237,584,0"

echo "[BUILD] Kiểm tra & biên dịch week5_precland_app..."
cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" -j"$(nproc)" >/dev/null
mkdir -p "$LOG_DIR"

resolve_case() {
  local CASE_KEY="$1"
  START_N=-2.5; START_E=0.0; ALT=8.0; CUT_ALT=-1.0; STRICT_VAL=1
  case "$CASE_KEY" in
    forward)     START_N=-2.5; START_E=0.0 ;;
    backward)    START_N=2.5;  START_E=0.0 ;;
    right)       START_N=0.0;  START_E=-2.5 ;;
    left)        START_N=0.0;  START_E=2.5 ;;
    cut_strict0) START_N=-2.0; START_E=0.0; ALT=9.0; CUT_ALT=5.5; STRICT_VAL=0 ;;
    cut_strict1) START_N=-2.0; START_E=0.0; ALT=9.0; CUT_ALT=5.5; STRICT_VAL=1 ;;
    cut_strict2) START_N=-2.0; START_E=0.0; ALT=9.0; CUT_ALT=5.5; STRICT_VAL=2 ;;
    *)
      echo "Ca không hợp lệ: '$CASE_KEY'"
      echo "Hỗ trợ: random | forward | backward | right | left | cut_strict0 | cut_strict1 | cut_strict2"
      exit 1
      ;;
  esac
}

stop_gz_stack() {
  pkill -TERM -f "[g]z sim" 2>/dev/null || true
  pkill -TERM -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
  pkill -KILL -f "[g]z sim" 2>/dev/null || true
  pkill -KILL -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
}

GZ_PID=""
SITL_PID=""
cleanup_gz() {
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
  stop_gz_stack
}

run_gazebo_case() {
  local HEADLESS_FLAG="$1"
  local CASE_KEY="$2"
  local CASE_TAG="$3"
  resolve_case "$CASE_KEY"

  local WORK_DIR="$LOG_DIR/sitl_work_gz_${CASE_TAG}"
  rm -rf "$WORK_DIR"
  mkdir -p "$WORK_DIR"

  stop_gz_stack
  trap cleanup_gz EXIT

  local GZ_FLAGS="-r"
  local UI_LABEL="GUI"
  if [[ "$HEADLESS_FLAG" -eq 1 ]]; then
    GZ_FLAGS="-s -r"
    UI_LABEL="HEADLESS"
  fi

  echo "=========================================================================="
  echo " [WEEK 5B - GAZEBO ${UI_LABEL}] CASE: ${CASE_TAG} (không Camera, không Console/Map)"
  echo " Start=(N=${START_N}m, E=${START_E}m, Alt=${ALT}m) | Cut=${CUT_ALT}m | Strict=${STRICT_VAL}"
  echo "=========================================================================="

  setsid gz sim $GZ_FLAGS -v3 "$WORLD_FILE" >"$LOG_DIR/gz_${CASE_TAG}.log" 2>&1 &
  GZ_PID=$!
  sleep 4

  (
    cd "$WORK_DIR"
    exec "$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
      -I0 \
      --model JSON \
      --home "$GZ_START_LOC" \
      --defaults "$PARM_BASE,$PARM_GZ,$PARM_FILE,$PARM_GZ_OVR" \
      --serial0 "udpclient:127.0.0.1:14551"
  ) >"$LOG_DIR/sitl_gz_${CASE_TAG}.log" 2>&1 &
  SITL_PID=$!

  local RC=0
  "$BIN_PATH" \
    --mode synthetic \
    --case-name "week5b_gz_${CASE_TAG}" \
    --port 14551 \
    --alt "$ALT" \
    --start-north "$START_N" \
    --start-east "$START_E" \
    --cut-target-alt "$CUT_ALT" \
    --plnd-strict "$STRICT_VAL" \
    --stage-timeout 150 \
    --log-file "$LOG_DIR/week5b_gz_${CASE_TAG}.log" \
    --csv-summary "$GZ_CSV_FILE" || RC=$?

  return "$RC"
}

run_headless_case() {
  local INSTANCE="$1"
  local PORT="$2"
  local CASE_NAME="$3"
  local START_N="$4"
  local START_E="$5"
  local ALT="$6"
  local CUT_ALT="$7"
  local STRICT_VAL="$8"
  local OUT_CSV="${9:-$CSV_FILE}"

  local WORK_DIR="$LOG_DIR/sitl_work_${CASE_NAME}"
  rm -rf "$WORK_DIR"
  mkdir -p "$WORK_DIR"

  (
    cd "$WORK_DIR"
    exec "$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
      -I"$INSTANCE" \
      --model quad \
      --home "$START_LOC" \
      --defaults "$PARM_BASE,$PARM_FILE" \
      --serial0 "udpclient:127.0.0.1:${PORT}"
  ) >"$LOG_DIR/sitl_${CASE_NAME}.log" 2>&1 &
  local PID=$!

  sleep 1
  local RC=0
  "$BIN_PATH" \
    --mode synthetic \
    --case-name "$CASE_NAME" \
    --port "$PORT" \
    --alt "$ALT" \
    --start-north "$START_N" \
    --start-east "$START_E" \
    --cut-target-alt "$CUT_ALT" \
    --plnd-strict "$STRICT_VAL" \
    --stage-timeout 130 \
    --log-file "$LOG_DIR/${CASE_NAME}.log" \
    --csv-summary "$OUT_CSV" || RC=$?

  kill "$PID" 2>/dev/null || true
  wait "$PID" 2>/dev/null || true
  return "$RC"
}

# Phân tích tham số gọn nhẹ
CASE_ARG="random"
HEADLESS=0
SEED=""
RUN_SUITE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --suite) RUN_SUITE=1; shift ;;
    --headless) HEADLESS=1; shift ;;
    --seed) SEED="$2"; shift 2 ;;
    -h|--help)
      echo "Cách dùng:"
      echo "  $0 [random|forward|backward|right|left|cut_strict0|cut_strict1|cut_strict2] [--seed N] [--headless]"
      echo "  $0 --suite   # Chạy song song 7 ca SITL thuần (--model quad) xuất week5_summary.csv"
      echo "Mặc định: mở Gazebo Sim 8 3D với ca 'random' (bốc thăm 1 trong 4 hướng BODY_FRD)."
      exit 0
      ;;
    *) CASE_ARG="$1"; shift ;;
  esac
done

if [[ "$RUN_SUITE" -eq 1 ]]; then
  echo "=========================================================================="
  echo " CHẠY TRỌN BỘ KIỂM THỬ TUẦN 5B: 4 HƯỚNG LỆCH BODY_FRD & 3 CA PLND_STRICT"
  echo "=========================================================================="

  echo "[BATCH 1/2] Kiểm chứng 4 hướng lệch trong hệ BODY_FRD (Trước, Sau, Phải, Trái)..."
  run_headless_case 1 14561 "week5b_dir_forward"  -2.5  0.0  8.0 -1.0 1 "$CSV_FILE" >"$LOG_DIR/stdout_dir_forward.txt" 2>&1 &
  P1=$!
  run_headless_case 2 14571 "week5b_dir_backward"  2.5  0.0  8.0 -1.0 1 "$CSV_FILE" >"$LOG_DIR/stdout_dir_backward.txt" 2>&1 &
  P2=$!
  run_headless_case 3 14581 "week5b_dir_right"     0.0 -2.5  8.0 -1.0 1 "$CSV_FILE" >"$LOG_DIR/stdout_dir_right.txt" 2>&1 &
  P3=$!
  run_headless_case 4 14591 "week5b_dir_left"      0.0  2.5  8.0 -1.0 1 "$CSV_FILE" >"$LOG_DIR/stdout_dir_left.txt" 2>&1 &
  P4=$!
  wait "$P1" "$P2" "$P3" "$P4"

  echo "[BATCH 2/2] Kiểm chứng cắt luồng target tại Alt = 5.5 m với PLND_STRICT = 0, 1, 2..."
  run_headless_case 1 14561 "week5b_cut_strict0" -2.0 0.0 9.0 5.5 0 "$CSV_FILE" >"$LOG_DIR/stdout_cut_strict0.txt" 2>&1 &
  S0=$!
  run_headless_case 2 14571 "week5b_cut_strict1" -2.0 0.0 9.0 5.5 1 "$CSV_FILE" >"$LOG_DIR/stdout_cut_strict1.txt" 2>&1 &
  S1=$!
  run_headless_case 3 14581 "week5b_cut_strict2" -2.0 0.0 9.0 5.5 2 "$CSV_FILE" >"$LOG_DIR/stdout_cut_strict2.txt" 2>&1 &
  S2=$!
  wait "$S0" "$S1" "$S2"

  echo "=== BẢNG TỔNG HỢP CSV ($CSV_FILE) ==="
  cat "$CSV_FILE"
  exit 0
fi

if [[ "$CASE_ARG" == "random" ]]; then
  if [[ -z "$SEED" ]]; then
    SEED="$(date +%s)"
  fi
  PICKED="$(python3 -c "import random; r = random.Random(int('$SEED')); print(r.choice(['forward', 'backward', 'right', 'left']))")"
  echo "[RANDOM] SEED=${SEED} -> chọn hướng '${PICKED}' (tái lập: $0 random --seed ${SEED})"
  run_gazebo_case "$HEADLESS" "$PICKED" "random_${SEED}_${PICKED}"
else
  run_gazebo_case "$HEADLESS" "$CASE_ARG" "$CASE_ARG"
fi
