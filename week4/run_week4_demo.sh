#!/usr/bin/env bash
set -euo pipefail

WEEK4_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MON_DIR="$WEEK4_DIR/qt_lua_monitor"
BUILD_DIR="$MON_DIR/build"
BIN_PATH="$BUILD_DIR/qt_lua_monitor"

chmod +x "$WEEK4_DIR/run_sitl_lua.sh"
mkdir -p "$WEEK4_DIR/logs"

echo "[STEP 1] Build app giám sát C++/Qt (qt_lua_monitor) bằng CMake..."
cmake -S "$MON_DIR" -B "$BUILD_DIR"
cmake --build "$BUILD_DIR" -j"$(nproc)"

run_case() {
  local LABEL="$1"
  local EXTRA_PARM="$2"
  local LOG_FILE="$3"
  local SITL_LOG="$WEEK4_DIR/logs/sitl_${LABEL}.log"

  echo ""
  echo "======================================================================"
  echo " CHẠY KIỂM THỬ LUA: $LABEL"
  echo "======================================================================"

  pkill -f "arducopter.*--model" 2>/dev/null || true
  sleep 1

  "$WEEK4_DIR/run_sitl_lua.sh" --headless "$EXTRA_PARM" >"$SITL_LOG" 2>&1 &
  local SITL_PID=$!

  sleep 1
  "$BIN_PATH" --port 14551 --log-file "$LOG_FILE"
  local RC=$?

  kill "$SITL_PID" 2>/dev/null || true
  pkill -f "arducopter.*--model" 2>/dev/null || true
  wait "$SITL_PID" 2>/dev/null || true
  return "$RC"
}

if [[ "${1:-all}" == "run1" ]]; then
  run_case "run1_default" "" "$WEEK4_DIR/logs/lua_run1_default.log"
elif [[ "${1:-all}" == "run2" ]]; then
  run_case "run2_modified" "$WEEK4_DIR/sitl_lua_modified.parm" "$WEEK4_DIR/logs/lua_run2_modified.log"
else
  run_case "run1_default" "" "$WEEK4_DIR/logs/lua_run1_default.log"
  run_case "run2_modified" "$WEEK4_DIR/sitl_lua_modified.parm" "$WEEK4_DIR/logs/lua_run2_modified.log"
fi
