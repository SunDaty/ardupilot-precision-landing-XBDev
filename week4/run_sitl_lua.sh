#!/usr/bin/env bash
set -euo pipefail

WEEK4_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUPILOT_DIR="$HOME/ardupilot"
ARDUPILOT_GAZEBO_DIR="$HOME/ardupilot_gazebo"
RUN_DIR="$WEEK4_DIR/sitl_run"
WORLD_FILE="$WEEK4_DIR/worlds/week4_lua_world.sdf"
PARM_SYS="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm"
PARM_GZ="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm"
PARM_LUA="$WEEK4_DIR/sitl_lua.parm"
PARM_GZ_OVR="$WEEK4_DIR/sitl_lua_gazebo.parm"
START_LOC="-35.363262,149.165237,584,0"

export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO_DIR/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$WEEK4_DIR/worlds:$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds:${GZ_SIM_RESOURCE_PATH:-}"

HEADLESS=0
EXTRA_PARM=""
for arg in "$@"; do
  case "$arg" in
    --headless) HEADLESS=1 ;;
    *) EXTRA_PARM="$arg" ;;
  esac
done

rm -rf "$RUN_DIR"
mkdir -p "$RUN_DIR/scripts" "$WEEK4_DIR/logs"
cp "$WEEK4_DIR/scripts/xb_guided_demo.lua" "$RUN_DIR/scripts/"

DEFAULTS="$PARM_SYS,$PARM_GZ,$PARM_LUA"
if [[ -n "$EXTRA_PARM" && -f "$EXTRA_PARM" ]]; then
  DEFAULTS="$DEFAULTS,$EXTRA_PARM"
fi
DEFAULTS="$DEFAULTS,$PARM_GZ_OVR"

GZ_FLAGS="-r"
if [[ "$HEADLESS" -eq 1 ]]; then
  GZ_FLAGS="-s -r"
fi

stop_gz_stack() {
  pkill -TERM -f "[g]z sim" 2>/dev/null || true
  pkill -TERM -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
  pkill -KILL -f "[g]z sim" 2>/dev/null || true
  pkill -KILL -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
}

GZ_PID=""
cleanup() {
  if [[ -n "${GZ_PID:-}" ]]; then
    kill -TERM -- -"$GZ_PID" 2>/dev/null || true
    sleep 1
    kill -KILL -- -"$GZ_PID" 2>/dev/null || true
    wait "$GZ_PID" 2>/dev/null || true
  fi
  stop_gz_stack
}
trap cleanup EXIT

stop_gz_stack
setsid gz sim $GZ_FLAGS -v3 "$WORLD_FILE" >"$WEEK4_DIR/logs/gz_lua.log" 2>&1 &
GZ_PID=$!
sleep 4

echo "============================================================"
echo " ArduCopter SITL + Lua Scripting + Gazebo Sim 8 (Tuần 4)"
echo " - Script : $RUN_DIR/scripts/xb_guided_demo.lua"
echo " - World  : $WORLD_FILE"
echo " - Params : $DEFAULTS"
echo "============================================================"

cd "$RUN_DIR"
"$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
  -I0 \
  --model JSON \
  --home "$START_LOC" \
  --defaults "$DEFAULTS" \
  --serial0 "udpclient:127.0.0.1:14551"
