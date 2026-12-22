#!/usr/bin/env bash
# =============================================================================
# env.sh — Thiết lập biến môi trường cho dự án Tuần 5 (Precision Landing Synthetic)
# Sử dụng: source /home/nxd/INTERN_TERM/week5/env.sh
# =============================================================================

export WEEK5_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ARDUPILOT_DIR="$HOME/ardupilot"
export ARDUPILOT_GAZEBO_DIR="$HOME/ardupilot_gazebo"

# Đường dẫn plugin/model/world cho chế độ quan sát Gazebo 3D tùy chọn (không thêm phụ thuộc build C++)
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO_DIR/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$WEEK5_ROOT/worlds:$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds:${GZ_SIM_RESOURCE_PATH:-}"

# Đưa mavproxy.py (~/.local/bin) vào PATH
export PATH="$HOME/.local/bin:$PATH"
