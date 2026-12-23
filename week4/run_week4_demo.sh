#!/usr/bin/env bash
set -euo pipefail

WEEK4_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUPILOT_DIR="$HOME/ardupilot"
ARDUPILOT_GAZEBO_DIR="$HOME/ardupilot_gazebo"
MON_DIR="$WEEK4_DIR/qt_lua_monitor"
BUILD_DIR="$MON_DIR/build"
BIN_PATH="$BUILD_DIR/qt_lua_monitor"
WORLD_FILE="$WEEK4_DIR/worlds/week4_lua_world.sdf"
PARM_SYS="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm"
PARM_GZ="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm"
PARM_LUA="$WEEK4_DIR/sitl_lua.parm"
PARM_MOD="$WEEK4_DIR/sitl_lua_modified.parm"
PARM_GZ_OVR="$WEEK4_DIR/sitl_lua_gazebo.parm"
START_LOC="-35.363262,149.165237,584,0"

export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO_DIR/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$WEEK4_DIR/worlds:$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds:${GZ_SIM_RESOURCE_PATH:-}"

CASE_ARG=""
HEADLESS=0
for arg in "$@"; do
  case "$arg" in
    --headless) HEADLESS=1 ;;
    run1|run2|all) CASE_ARG="$arg" ;;
    -h|--help)
      echo "Cách dùng: $0 [run1|run2|all] [--headless]"
      echo "  Mặc định mở Gazebo Sim 8 3D với run1 (Alt=10m, Dist=15m Bắc)"
      echo "  --headless không kèm case sẽ chạy tự động cả run1 và run2."
      exit 0
      ;;
    *)
      echo "Tham số không hợp lệ: '$arg' (hỗ trợ: run1 | run2 | all | --headless)"
      exit 1
      ;;
  esac
done

if [[ -z "$CASE_ARG" ]]; then
  if [[ "$HEADLESS" -eq 1 ]]; then
    CASE_ARG="all"
  else
    CASE_ARG="run1"
  fi
fi

mkdir -p "$WEEK4_DIR/logs"
echo "[STEP 1] Build app giám sát C++/Qt (qt_lua_monitor) bằng CMake..."
cmake -S "$MON_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" -j"$(nproc)" >/dev/null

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
trap cleanup_gz EXIT

run_case() {
  local LABEL="$1"
  local EXTRA_PARM="$2"
  local LOG_FILE="$3"
  local RUN_DIR="$WEEK4_DIR/sitl_run_${LABEL}"
  local GZ_LOG="$WEEK4_DIR/logs/gz_week4_${LABEL}.log"
  local SITL_LOG="$WEEK4_DIR/logs/sitl_gz_week4_${LABEL}.log"

  stop_gz_stack
  rm -rf "$RUN_DIR"
  mkdir -p "$RUN_DIR/scripts"
  cp "$WEEK4_DIR/scripts/xb_guided_demo.lua" "$RUN_DIR/scripts/"

  local DEFAULTS="$PARM_SYS,$PARM_GZ,$PARM_LUA"
  if [[ -n "$EXTRA_PARM" && -f "$EXTRA_PARM" ]]; then
    DEFAULTS="$DEFAULTS,$EXTRA_PARM"
  fi
  DEFAULTS="$DEFAULTS,$PARM_GZ_OVR"

  local GZ_FLAGS="-r"
  local UI_LABEL="GUI"
  if [[ "$HEADLESS" -eq 1 ]]; then
    GZ_FLAGS="-s -r"
    UI_LABEL="HEADLESS"
  fi

  echo ""
  echo "======================================================================"
  echo " [WEEK 4 - GAZEBO ${UI_LABEL}] LUA SCRIPTING: $LABEL"
  echo "======================================================================"

  setsid gz sim $GZ_FLAGS -v3 "$WORLD_FILE" >"$GZ_LOG" 2>&1 &
  GZ_PID=$!
  sleep 4

  (
    cd "$RUN_DIR"
    exec "$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
      -I0 \
      --model JSON \
      --home "$START_LOC" \
      --defaults "$DEFAULTS" \
      --serial0 "udpclient:127.0.0.1:14551"
  ) >"$SITL_LOG" 2>&1 &
  SITL_PID=$!

  local RC=0
  "$BIN_PATH" --port 14551 --log-file "$LOG_FILE" || RC=$?

  cleanup_gz
  GZ_PID=""
  SITL_PID=""
  return "$RC"
}

if [[ "$CASE_ARG" == "run1" ]]; then
  run_case "run1" "" "$WEEK4_DIR/logs/lua_gz_run1.log"
elif [[ "$CASE_ARG" == "run2" ]]; then
  run_case "run2" "$PARM_MOD" "$WEEK4_DIR/logs/lua_gz_run2.log"
else
  run_case "run1" "" "$WEEK4_DIR/logs/lua_gz_run1.log"
  run_case "run2" "$PARM_MOD" "$WEEK4_DIR/logs/lua_gz_run2.log"
fi
