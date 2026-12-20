#!/usr/bin/env bash
set -euo pipefail

export PATH="$HOME/.local/bin:$PATH"
WEEK3_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WEEK2_DIR="$WEEK3_DIR/../week2"
PROJ_DIR="$WEEK3_DIR/qt_mavlink_offboard"
BUILD_DIR="$PROJ_DIR/build"
BIN_PATH="$BUILD_DIR/qt_mavlink_offboard"

echo "[STEP 1] Cấu hình & Build ứng dụng C++/Qt từ terminal bằng CMake..."
cmake -S "$PROJ_DIR" -B "$BUILD_DIR"
cmake --build "$BUILD_DIR" -j"$(nproc)"

echo "[STEP 2] Kiểm tra tiến trình ArduCopter SITL..."
if pgrep -x "arducopter" >/dev/null 2>&1; then
  echo "[INFO] Phát hiện ArduCopter SITL đang chạy. Chạy trực tiếp qt_mavlink_offboard..."
  exec "$BIN_PATH" "$@"
fi

echo "[INFO] Tự động khởi chạy ArduCopter SITL nền (dùng cấu hình chuẩn Tuần 2)..."
mkdir -p "$WEEK3_DIR/logs"
SITL_LOG="$WEEK3_DIR/logs/sitl_stdout.log"

if [[ "${1:-}" == "--headless" ]]; then
  shift
  "$WEEK2_DIR/run_sitl_week2.sh" --headless >"$SITL_LOG" 2>&1 &
elif [[ -n "${DISPLAY:-}" ]]; then
  "$WEEK2_DIR/run_sitl_week2.sh" >"$SITL_LOG" 2>&1 &
else
  "$WEEK2_DIR/run_sitl_week2.sh" --headless >"$SITL_LOG" 2>&1 &
fi
SITL_PID=$!

cleanup() {
  echo "[INFO] Dọn dẹp tiến trình SITL (PID=$SITL_PID)..."
  kill "$SITL_PID" 2>/dev/null || true
  pkill -f "arducopter.*--model" 2>/dev/null || true
}
trap cleanup EXIT

sleep 2
"$BIN_PATH" "$@"
