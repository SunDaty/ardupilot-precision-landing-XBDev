#!/usr/bin/env bash
set -euo pipefail

export PATH="$HOME/.local/bin:$PATH"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

chmod +x "$SCRIPT_DIR/run_sitl_week2.sh" "$SCRIPT_DIR/fly_square_mission.py"

# Nếu SITL đã được bật sẵn ở một terminal khác (ví dụ qua ./run_sitl_week2.sh),
# chỉ cần chạy thẳng script Python kết nối vào cổng 14551.
if pgrep -x "arducopter" >/dev/null 2>&1; then
  echo "[INFO] Phát hiện ArduCopter SITL đang chạy. Khởi chạy trực tiếp fly_square_mission.py..."
  exec python3 "$SCRIPT_DIR/fly_square_mission.py" "$@"
fi

echo "[INFO] Chưa có ArduCopter SITL nào đang chạy. Tự động khởi chạy SITL nền + fly_square_mission.py..."
SITL_LOG="$SCRIPT_DIR/logs/sitl_stdout.log"
mkdir -p "$SCRIPT_DIR/logs"

if [[ "${1:-}" == "--headless" ]]; then
  shift
  "$SCRIPT_DIR/run_sitl_week2.sh" --headless >"$SITL_LOG" 2>&1 &
elif [[ -n "${DISPLAY:-}" ]]; then
  "$SCRIPT_DIR/run_sitl_week2.sh" >"$SITL_LOG" 2>&1 &
else
  "$SCRIPT_DIR/run_sitl_week2.sh" --headless >"$SITL_LOG" 2>&1 &
fi
SITL_PID=$!

cleanup() {
  echo "[INFO] Đang dọn dẹp tiến trình SITL (PID=$SITL_PID)..."
  kill "$SITL_PID" 2>/dev/null || true
  pkill -f "arducopter.*--model" 2>/dev/null || true
}
trap cleanup EXIT

sleep 3
python3 "$SCRIPT_DIR/fly_square_mission.py" "$@"
