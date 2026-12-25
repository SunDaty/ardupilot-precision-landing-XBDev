#!/usr/bin/env bash
# =============================================================================
# env.sh — Thiết lập biến môi trường cho dự án Tuần 7 (week7)
# (Calib camera, nhận diện ArUco/AprilTag & điều khiển Gazebo)
# Sử dụng: source /home/nxd/INTERN_TERM/week7/env.sh
# =============================================================================

export WEEK7_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export WING_PROJECT_ROOT="$WEEK7_ROOT" # Bí danh tương thích cho scripts
export WEEK6_ROOT="$(cd "$WING_PROJECT_ROOT/../week6" && pwd)"
export ARDUPILOT_DIR="$HOME/ardupilot"
export ARDUPILOT_GAZEBO_DIR="$HOME/ardupilot_gazebo"
export MAVLINK_INCLUDE_DIR="$ARDUPILOT_DIR/build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0"

# Đưa mavproxy.py (~/.local/bin) vào PATH
export PATH="$HOME/.local/bin:$PATH"

# Liên kết plugin hệ thống và thư mục models/worlds cho Gazebo Sim 8
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO_DIR/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$WEEK6_ROOT/models:$WEEK6_ROOT/worlds:$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds:${GZ_SIM_RESOURCE_PATH:-}"
