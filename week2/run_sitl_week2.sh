#!/usr/bin/env bash
set -euo pipefail

# Đảm bảo mavproxy.py trong ~/.local/bin nằm trong PATH
export PATH="$HOME/.local/bin:$PATH"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUPILOT_DIR="$HOME/ardupilot"
PARAM_FILE="$SCRIPT_DIR/sitl_copter.parm"

# Kịch bản SITL tái lập:
# - Frame: quad (mặc định) hoặc gazebo-iris
# - Điểm xuất phát (Start Location): CMAC (-35.363262,149.165237,584,353)
# - File tham số: sitl_copter.parm
# - Cổng kết nối UDP:
#     + 127.0.0.1:14550 (cho GCS / QGroundControl / MAVProxy)
#     + 127.0.0.1:14551 (dành riêng cho script Python pymavlink)
FRAME="quad"
START_LOC="-35.363262,149.165237,584,353"
UDP_GCS="udp:127.0.0.1:14550"
UDP_PYTHON="udp:127.0.0.1:14551"

if [[ ! -f "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" ]]; then
  echo "[ERROR] Không tìm thấy sim_vehicle.py tại $ARDUPILOT_DIR"
  exit 1
fi

MODE="${1:-gui}"

echo "============================================================"
echo " Khởi chạy kịch bản ArduCopter SITL Tuần 2 (Tái lập)"
echo " - Frame          : $FRAME"
echo " - Start Location : $START_LOC"
echo " - Param File     : $PARAM_FILE"
echo " - UDP Outputs    : $UDP_GCS (GCS) | $UDP_PYTHON (Python)"
echo "============================================================"

NO_REBUILD_FLAG=""
if [[ -x "$ARDUPILOT_DIR/build/sitl/bin/arducopter" ]]; then
  NO_REBUILD_FLAG="-N"
fi

cd "$ARDUPILOT_DIR"

if [[ "$MODE" == "--headless" ]]; then
  # Chạy trực tiếp binary arducopter SITL ở chế độ headless (không cần xterm/GUI)
  # với đúng frame, điểm xuất phát, file tham số và 2 cổng UDP (14550 cho GCS, 14551 cho Python)
  mkdir -p "$SCRIPT_DIR/sitl_run"
  cd "$SCRIPT_DIR/sitl_run"
  exec "$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
    --model "$FRAME" \
    --home "$START_LOC" \
    --defaults "$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm,$PARAM_FILE" \
    --serial0 "udpclient:127.0.0.1:14551" \
    --serial1 "udpclient:127.0.0.1:14550"
elif [[ "$MODE" == "--gazebo" ]]; then
  exec Tools/autotest/sim_vehicle.py \
    $NO_REBUILD_FLAG \
    -v ArduCopter \
    -f gazebo-iris \
    --model JSON \
    -l "$START_LOC" \
    --add-param-file="$PARAM_FILE" \
    --out="$UDP_GCS" \
    --out="$UDP_PYTHON" \
    --console --map
else
  exec Tools/autotest/sim_vehicle.py \
    $NO_REBUILD_FLAG \
    -v ArduCopter \
    -f "$FRAME" \
    -l "$START_LOC" \
    --add-param-file="$PARAM_FILE" \
    --out="$UDP_GCS" \
    --out="$UDP_PYTHON" \
    --console --map
fi
