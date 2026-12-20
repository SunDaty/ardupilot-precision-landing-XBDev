#!/usr/bin/env bash
set -euo pipefail

export PATH="$HOME/.local/bin:$PATH"
WEEK4_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUPILOT_DIR="$HOME/ardupilot"
RUN_DIR="$WEEK4_DIR/sitl_run"
PARAM_BASE="$WEEK4_DIR/sitl_lua.parm"
START_LOC="-35.363262,149.165237,584,353"

MODE="${1:-gui}"
EXTRA_PARM="${2:-}"

# Chuẩn bị thư mục làm việc của SITL chứa thư mục scripts/ để ArduCopter tự nạp Lua script
rm -rf "$RUN_DIR"
mkdir -p "$RUN_DIR/scripts"
cp "$WEEK4_DIR/scripts/xb_guided_demo.lua" "$RUN_DIR/scripts/"

DEFAULTS="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm,$PARAM_BASE"
if [[ -n "$EXTRA_PARM" && -f "$EXTRA_PARM" ]]; then
  DEFAULTS="$DEFAULTS,$EXTRA_PARM"
fi

echo "============================================================"
echo " Khởi chạy ArduCopter SITL + Lua Scripting (Tuần 4)"
echo " - Workdir / scripts : $RUN_DIR/scripts/xb_guided_demo.lua"
echo " - Param defaults    : $DEFAULTS"
echo "============================================================"

cd "$RUN_DIR"

if [[ "$MODE" == "--headless" ]]; then
  exec "$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
    --model quad \
    --home "$START_LOC" \
    --defaults "$DEFAULTS" \
    --serial0 "udpclient:127.0.0.1:14551" \
    --serial1 "udpclient:127.0.0.1:14550"
else
  ADD_PARMS=("--add-param-file=$PARAM_BASE")
  if [[ -n "$EXTRA_PARM" && -f "$EXTRA_PARM" ]]; then
    ADD_PARMS+=("--add-param-file=$EXTRA_PARM")
  fi
  exec "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
    -N -w \
    -v ArduCopter \
    -f quad \
    -l "$START_LOC" \
    "${ADD_PARMS[@]}" \
    --out=udp:127.0.0.1:14550 \
    --out=udp:127.0.0.1:14551 \
    --console --map
fi
