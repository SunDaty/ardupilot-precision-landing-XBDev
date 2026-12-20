#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"

APP_DIR="$WEEK6_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/week6_precland_app"
GEN_BIN="$BUILD_DIR/generate_precland_assets"
CFG_YAML="$WEEK6_ROOT/config/camera_and_tag.yaml"
WORLD_FILE="$WEEK6_ROOT/worlds/precision_landing_world.sdf"
PARM_BASE="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm"
PARM_GZ="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm"
PARM_PLND="$WEEK6_ROOT/config/sitl_plnd_gazebo.parm"
LOG_DIR="$WEEK6_ROOT/logs"
CSV_FILE="$LOG_DIR/week6_acceptance_summary.csv"
START_LOC="-35.363262,149.165237,584,0"

mkdir -p "$LOG_DIR"

cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" -j"$(nproc)" >/dev/null

if [[ ! -f "$WEEK6_ROOT/models/aruco_landing_pad/materials/textures/apriltag_36h11_id0.png" ]]; then
  "$GEN_BIN" "$WEEK6_ROOT"
fi

stop_sim_stack() {
  pkill -TERM -f "[g]z sim" 2>/dev/null || true
  pkill -TERM -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
  pkill -KILL -f "[g]z sim" 2>/dev/null || true
  pkill -KILL -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
}

run_single_gazebo_case() {
  local CASE_NAME="$1"
  local START_N="$2"
  local START_E="$3"
  local ALT="$4"
  local CUT_ALT="$5"
  local STRICT_VAL="$6"
  local UI_MODE="$7"          # headless | gui
  local SNAPSHOT_PATH="$8"    # optional
  local OUT_CSV="${9:-$CSV_FILE}"

  stop_sim_stack

  local WORK_DIR="$LOG_DIR/sitl_work_${CASE_NAME}"
  rm -rf "$WORK_DIR"
  mkdir -p "$WORK_DIR"

  echo ""
  echo "=========================================================================="
  echo " [GAZEBO] CASE: $CASE_NAME | Start=(N=${START_N}m, E=${START_E}m, Alt=${ALT}m) | Cut=${CUT_ALT}m | Strict=${STRICT_VAL}"
  echo "=========================================================================="

  local GZ_FLAGS="-s -r"
  local APP_UI="--headless"
  if [[ "$UI_MODE" == "gui" ]]; then
    GZ_FLAGS="-r"
    APP_UI="--gui"
  fi

  setsid gz sim $GZ_FLAGS -v3 "$WORLD_FILE" >"$LOG_DIR/gz_${CASE_NAME}.log" 2>&1 &
  local GZ_PID=$!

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
  local SITL_PID=$!

  local RC=0
  local EXTRA_ARGS=()
  if [[ -n "$SNAPSHOT_PATH" ]]; then
    EXTRA_ARGS+=(--save-snapshot "$SNAPSHOT_PATH")
  fi

  "$BIN_PATH" \
    --mode gazebo \
    --case-name "$CASE_NAME" \
    --port 14551 \
    --alt "$ALT" \
    --start-north "$START_N" \
    --start-east "$START_E" \
    --pad-north 0.0 \
    --pad-east 0.0 \
    --cut-target-alt "$CUT_ALT" \
    --plnd-strict "$STRICT_VAL" \
    --vision-config "$CFG_YAML" \
    --stage-timeout 150 \
    "$APP_UI" \
    "${EXTRA_ARGS[@]}" \
    --log-file "$LOG_DIR/${CASE_NAME}.log" \
    --csv-summary "$OUT_CSV" || RC=$?

  kill -TERM "$SITL_PID" 2>/dev/null || true
  kill -TERM -- -"$GZ_PID" 2>/dev/null || true
  sleep 1
  kill -KILL "$SITL_PID" 2>/dev/null || true
  kill -KILL -- -"$GZ_PID" 2>/dev/null || true
  wait "$SITL_PID" 2>/dev/null || true
  wait "$GZ_PID" 2>/dev/null || true
  stop_sim_stack
  return "$RC"
}

MODE="${1:---suite}"

case "$MODE" in
  --smoke)
    SMOKE_CSV="$LOG_DIR/week6_smoke.csv"
    rm -f "$SMOKE_CSV"
    run_single_gazebo_case "week6_smoke_pos1_se" -1.8 1.5 5.0 -1.0 1 headless "$LOG_DIR/week6_gazebo_smoke.png" "$SMOKE_CSV"
    cat "$SMOKE_CSV"
    ;;
  --suite)
    rm -f "$CSV_FILE"
    run_single_gazebo_case "week6_gz_pos1_se"            -1.8  1.5 5.0 -1.0 1 headless "" "$CSV_FILE"
    run_single_gazebo_case "week6_gz_pos2_nw"             1.8 -1.6 5.0 -1.0 1 headless "" "$CSV_FILE"
    run_single_gazebo_case "week6_gz_pos3_ne_distractor"  1.6  1.5 5.0 -1.0 1 headless "$LOG_DIR/week6_gazebo_overlay.png" "$CSV_FILE"
    run_single_gazebo_case "week6_gz_lost_tag"           -1.5  1.0 5.2  3.2 1 headless "" "$CSV_FILE"
    echo ""
    echo "=== BẢNG TỔNG HỢP NGHIỆM THU TUẦN 6 ($CSV_FILE) ==="
    cat "$CSV_FILE"
    ;;
  pos1)
    run_single_gazebo_case "gui_pos1_se" -1.8 1.5 5.0 -1.0 1 gui "" "$CSV_FILE"
    ;;
  pos2)
    run_single_gazebo_case "gui_pos2_nw" 1.8 -1.6 5.0 -1.0 1 gui "" "$CSV_FILE"
    ;;
  pos3)
    run_single_gazebo_case "gui_pos3_ne_distractor" 1.6 1.5 5.0 -1.0 1 gui "$LOG_DIR/week6_gazebo_overlay.png" "$CSV_FILE"
    ;;
  lost)
    run_single_gazebo_case "gui_lost_tag" -1.5 1.0 5.2 3.2 1 gui "" "$CSV_FILE"
    ;;
  *)
    echo "Cách dùng: $0 [--smoke | --suite | pos1 | pos2 | pos3 | lost]"
    exit 1
    ;;
esac
