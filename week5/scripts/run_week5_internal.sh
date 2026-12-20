#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"

APP_DIR="$WEEK5_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/week5_precland_app"
PARM_FILE="$WEEK5_ROOT/config/sitl_plnd_internal.parm"
LOG_DIR="$WEEK5_ROOT/logs"
CSV_FILE="$LOG_DIR/week5_summary.csv"
START_LOC="-35.363262,149.165237,584,353"

cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" -j"$(nproc)" >/dev/null
mkdir -p "$LOG_DIR"

if [[ "${1:-gui}" == "--headless" ]]; then
  WORK_DIR="$LOG_DIR/sitl_work_internal"
  rm -rf "$WORK_DIR"
  mkdir -p "$WORK_DIR"

  echo "[WEEK 5A] Chạy kiểm thử Backend nội bộ SITL (PLND_TYPE=4, SIM_PLD_ENABLE=1)..."
  (
    cd "$WORK_DIR"
    exec "$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
      -I0 \
      --model quad \
      --home "$START_LOC" \
      --defaults "$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm,$PARM_FILE" \
      --serial0 "udpclient:127.0.0.1:14551" \
      --serial1 "udpclient:127.0.0.1:14550"
  ) >"$LOG_DIR/sitl_week5a_internal.log" 2>&1 &
  SITL_PID=$!

  cleanup() {
    kill "$SITL_PID" 2>/dev/null || true
    wait "$SITL_PID" 2>/dev/null || true
  }
  trap cleanup EXIT

  sleep 1
  "$BIN_PATH" \
    --mode internal \
    --case-name week5a_internal_beacon \
    --port 14551 \
    --alt 8.0 \
    --start-north -3.0 \
    --start-east 2.0 \
    --pad-north 0.0 \
    --pad-east 0.0 \
    --stage-timeout 110 \
    --log-file "$LOG_DIR/week5a_internal_beacon.log" \
    --csv-summary "$CSV_FILE"
else
  echo "[WEEK 5A - GUI] Mở SITL + MAVProxy Map/Console với PLND_TYPE=4..."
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
    --mode internal \
    --case-name week5a_internal_beacon \
    --port 14551 \
    --alt 8.0 \
    --start-north -3.0 \
    --start-east 2.0 \
    --log-file "$LOG_DIR/week5a_internal_beacon.log" \
    --csv-summary "$CSV_FILE"
fi
