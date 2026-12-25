#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"
source "$SCRIPT_DIR/lib_camera_select.sh"

APP_DIR="$WEEK7_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/webcam_calib_tool"

CAM=""
WIDTH="640"
HEIGHT="480"
COLS="9"
ROWS="6"
SQUARE_M="0.025"
OUT_PATH=""
VERIFY_PATH=""
EXTRA_ARGS=()
SHOW_HELP=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --cam) CAM="$2"; shift 2 ;;
    --width) WIDTH="$2"; shift 2 ;;
    --height) HEIGHT="$2"; shift 2 ;;
    --cols) COLS="$2"; shift 2 ;;
    --rows) ROWS="$2"; shift 2 ;;
    --square-m) SQUARE_M="$2"; shift 2 ;;
    --out) OUT_PATH="$2"; shift 2 ;;
    --verify) VERIFY_PATH="$2"; shift 2 ;;
    --fix-k3) EXTRA_ARGS+=(--fix-k3); shift ;;
    -h|--help) SHOW_HELP=1; shift ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

if [[ "$SHOW_HELP" -eq 1 ]]; then
  cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
  cmake --build "$BUILD_DIR" --target webcam_calib_tool -j"$(nproc)" >/dev/null
  "$BIN_PATH" --help
  exit 0
fi

# Tự mở menu nếu >= 2 cam, tự mở thẳng nếu 1 cam, tự tách YAML theo tên model camera
select_webcam_and_yaml "$CAM" "$OUT_PATH" "calib"
CAM="$SELECTED_CAM_INDEX"
OUT_PATH="$SELECTED_CALIB_YAML"

cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" --target webcam_calib_tool -j"$(nproc)" >/dev/null

CHILD_PID=""
cleanup() {
  if [[ -n "${CHILD_PID:-}" ]]; then
    kill -TERM -- -"$CHILD_PID" 2>/dev/null || true
    sleep 0.5
    kill -KILL -- -"$CHILD_PID" 2>/dev/null || true
    wait "$CHILD_PID" 2>/dev/null || true
    CHILD_PID=""
  fi
}
trap cleanup INT TERM EXIT

if [[ -n "$VERIFY_PATH" ]]; then
  if [[ "$VERIFY_PATH" == "auto" ]]; then
    VERIFY_PATH="$OUT_PATH"
  fi
  if [[ ! -f "$VERIFY_PATH" ]]; then
    echo "[ERROR] Không tìm thấy file --verify: $VERIFY_PATH" >&2
    exit 1
  fi
  EXTRA_ARGS+=(--verify "$VERIFY_PATH")
  echo "[VERIFY] Kiểm chứng file calib: $VERIFY_PATH (cam=$CAM)"
else
  echo "[CALIB] Chạy webcam_calib_tool (cam=$CAM) -> $OUT_PATH"
fi

setsid "$BIN_PATH" \
  --cam "$CAM" \
  --width "$WIDTH" \
  --height "$HEIGHT" \
  --cols "$COLS" \
  --rows "$ROWS" \
  --square-m "$SQUARE_M" \
  --out "$OUT_PATH" \
  "${EXTRA_ARGS[@]}" &
CHILD_PID=$!

RC=0
wait "$CHILD_PID" || RC=$?
CHILD_PID=""
exit "$RC"
