#!/usr/bin/env bash
set -euo pipefail

# Đảm bảo mavproxy.py trong ~/.local/bin nằm trong PATH
export PATH="$HOME/.local/bin:$PATH"

ARDUPILOT_DIR="$HOME/ardupilot"
GAZEBO_DIR="$HOME/ardupilot_gazebo"

if [[ ! -f "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" ]]; then
  echo "[ERROR] Không tìm thấy sim_vehicle.py tại $ARDUPILOT_DIR"
  exit 1
fi

if [[ "${1:-}" == "--gazebo" ]]; then
  echo "[INFO] Khởi chạy ArduCopter SITL kết nối Gazebo Sim 8 (gazebo-iris)..."
  echo "[NOTE] Hãy chắc chắn bạn đã chạy Gazebo ở một terminal khác:"
  echo "  export GZ_SIM_SYSTEM_PLUGIN_PATH=$GAZEBO_DIR/build:\$GZ_SIM_SYSTEM_PLUGIN_PATH"
  echo "  export GZ_SIM_RESOURCE_PATH=$GAZEBO_DIR/models:$GAZEBO_DIR/worlds:\$GZ_SIM_RESOURCE_PATH"
  echo "  gz sim -v4 -r iris_runway.sdf"
  echo ""
  cd "$ARDUPILOT_DIR"
  exec Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map
else
  echo "[INFO] Khởi chạy ArduCopter SITL thuần với MAVProxy (--console --map)..."
  cd "$ARDUPILOT_DIR"
  exec Tools/autotest/sim_vehicle.py -v ArduCopter --console --map
fi
