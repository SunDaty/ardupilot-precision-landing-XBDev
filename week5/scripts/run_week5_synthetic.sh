#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"

APP_DIR="$WEEK5_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/week5_precland_app"
PARM_FILE="$WEEK5_ROOT/config/sitl_plnd_mavlink.parm"
LOG_DIR="$WEEK5_ROOT/logs"
CSV_FILE="$LOG_DIR/week5_summary.csv"
START_LOC="-35.363262,149.165237,584,353"

echo "[BUILD] Kiểm tra & biên dịch week5_precland_app..."
cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" -j"$(nproc)" >/dev/null
mkdir -p "$LOG_DIR"

# Hàm chạy 1 ca kiểm thử độc lập trên instance SITL riêng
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
      --defaults "$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm,$PARM_FILE" \
      --serial0 "udpclient:127.0.0.1:${PORT}"
  ) >"$LOG_DIR/sitl_${CASE_NAME}.log" 2>&1 &
  local SITL_PID=$!

  sleep 1
  local RC=0
  "$BIN_PATH" \
    --mode synthetic \
    --case-name "$CASE_NAME" \
    --port "$PORT" \
    --alt "$ALT" \
    --start-north "$START_N" \
    --start-east "$START_E" \
    --pad-north 0.0 \
    --pad-east 0.0 \
    --cut-target-alt "$CUT_ALT" \
    --plnd-strict "$STRICT_VAL" \
    --stage-timeout 130 \
    --log-file "$LOG_DIR/${CASE_NAME}.log" \
    --csv-summary "$OUT_CSV" || RC=$?

  kill "$SITL_PID" 2>/dev/null || true
  wait "$SITL_PID" 2>/dev/null || true
  return "$RC"
}

MODE="${1:---suite}"

if [[ "$MODE" == "--smoke" ]]; then
  SMOKE_CSV="$LOG_DIR/week5_smoke.csv"
  rm -f "$SMOKE_CSV"
  echo "[WEEK 5 SMOKE] Kiểm chứng 1 ca headless (forward) — không ghi đè week5_summary.csv..."
  run_headless_case 0 14551 "week5_smoke_forward" -2.5 0.0 8.0 -1.0 1 "$SMOKE_CSV"
  cat "$SMOKE_CSV"
elif [[ "$MODE" == "--headless" || "$MODE" == "--suite" ]]; then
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
  echo "[BATCH 1/2] Hoàn thành 4 hướng lệch!"

  echo "[BATCH 2/2] Kiểm chứng cắt luồng target tại Alt = 5.5 m với PLND_STRICT = 0, 1, 2..."
  run_headless_case 1 14561 "week5b_cut_strict0" -2.0 0.0 9.0 5.5 0 "$CSV_FILE" >"$LOG_DIR/stdout_cut_strict0.txt" 2>&1 &
  S0=$!
  run_headless_case 2 14571 "week5b_cut_strict1" -2.0 0.0 9.0 5.5 1 "$CSV_FILE" >"$LOG_DIR/stdout_cut_strict1.txt" 2>&1 &
  S1=$!
  run_headless_case 3 14581 "week5b_cut_strict2" -2.0 0.0 9.0 5.5 2 "$CSV_FILE" >"$LOG_DIR/stdout_cut_strict2.txt" 2>&1 &
  S2=$!

  wait "$S0" "$S1" "$S2"
  echo "[BATCH 2/2] Hoàn thành 3 ca cắt target PLND_STRICT!"
  echo ""
  echo "=== BẢNG TỔNG HỢP CSV ($CSV_FILE) ==="
  cat "$CSV_FILE"
else
  CASE_KEY="$MODE"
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
      echo "Cách dùng: $0 [--smoke | --suite | forward | backward | right | left | cut_strict0 | cut_strict1 | cut_strict2]"
      exit 1
      ;;
  esac

  if ! pgrep -x "arducopter" >/dev/null 2>&1; then
    "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
      -N -w -v ArduCopter -f quad -l "$START_LOC" \
      --add-param-file="$PARM_FILE" \
      --out=udp:127.0.0.1:14550 \
      --out=udp:127.0.0.1:14551 \
      --console --map &
    SITL_PID=$!
    trap 'kill "$SITL_PID" 2>/dev/null || true' EXIT
    sleep 3
  fi

  "$BIN_PATH" \
    --mode synthetic \
    --case-name "gui_${CASE_KEY}" \
    --port 14551 \
    --alt "$ALT" \
    --start-north "$START_N" \
    --start-east "$START_E" \
    --cut-target-alt "$CUT_ALT" \
    --plnd-strict "$STRICT_VAL" \
    --stage-timeout 130 \
    --log-file "$LOG_DIR/gui_${CASE_KEY}.log"
fi
