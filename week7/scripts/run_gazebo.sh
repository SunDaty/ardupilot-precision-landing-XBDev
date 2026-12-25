#!/usr/bin/env bash
set -euo pipefail

# =============================================================================
# Script thống nhất chạy mô phỏng Gazebo với lựa chọn đơn giản: --A hoặc --B
#   --A : Phương án A (Precision Landing + căn hướng Yaw vòng kín)
#   --B : Phương án B1 (Webcam soi ArUco -> điều khiển drone Gazebo, tỉ lệ cố định)
#   --save : Ghi lại video .avi vào week7/logs/
# =============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

MODE=""
FORWARD_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --A)
      if [[ -n "$MODE" && "$MODE" != "A" ]]; then
        echo "[ERROR] Chỉ được chọn một trong hai cờ --A hoặc --B." >&2
        exit 1
      fi
      MODE="A"
      shift
      ;;
    --B)
      if [[ -n "$MODE" && "$MODE" != "B" ]]; then
        echo "[ERROR] Chỉ được chọn một trong hai cờ --A hoặc --B." >&2
        exit 1
      fi
      MODE="B"
      shift
      ;;
    -h|--help)
      cat <<EOF
Cách dùng:
  $0 --A [--save]
  $0 --B [--save] [--dict ...] [--target-id ...] [--marker-size ...] [--refine ...] [--mirror-preview]

Tùy chọn:
  --A      Phương án A: Precision Landing + căn hướng Yaw vòng kín trong Gazebo
  --B      Phương án B1: Webcam soi ArUco điều khiển vị trí drone Gazebo (tỉ lệ cố định trong code)
  --save   Ghi lại khung hình hiển thị thành file .avi trong week7/logs/
EOF
      exit 0
      ;;
    *)
      FORWARD_ARGS+=("$1")
      shift
      ;;
  esac
done

if [[ -z "$MODE" ]]; then
  echo "[ERROR] Vui lòng chọn chế độ --A hoặc --B. Xem trợ giúp bằng: $0 --help" >&2
  exit 1
fi

if [[ "$MODE" == "A" ]]; then
  exec "$SCRIPT_DIR/run_gazebo_precland_yaw.sh" "${FORWARD_ARGS[@]}"
else
  exec "$SCRIPT_DIR/run_webcam_gazebo_mirror.sh" "${FORWARD_ARGS[@]}"
fi
