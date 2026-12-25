#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"
source "$SCRIPT_DIR/lib_camera_select.sh"

APP_DIR="$WEEK7_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/wing_vision_app"

CAM=""
CALIB_PATH=""
DICT="aruco_4x4_50"
TARGET_ID="10"
MARKER_SIZE="0.12"
MOUNT="front_webcam"
REFINE=""
EXTRA_ARGS=()
SHOW_HELP=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --cam) CAM="$2"; shift 2 ;;
    --calib) CALIB_PATH="$2"; shift 2 ;;
    --dict) DICT="$2"; shift 2 ;;
    --target-id) TARGET_ID="$2"; shift 2 ;;
    --marker-size) MARKER_SIZE="$2"; shift 2 ;;
    --mount) MOUNT="$2"; shift 2 ;;
    --refine) REFINE="$2"; shift 2 ;;
    --ref-dist-m) EXTRA_ARGS+=(--ref-dist-m "$2"); shift 2 ;;
    --mirror-preview) EXTRA_ARGS+=(--mirror-preview); shift ;;
    --save) EXTRA_ARGS+=(--save); shift ;;
    -h|--help) SHOW_HELP=1; shift ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

if [[ "$SHOW_HELP" -eq 1 ]]; then
  cat <<EOF
Cách dùng:
  $0 [options]

Khi có >= 2 camera, script tự hiện menu chọn số và nạp YAML đúng theo model camera.
Luôn mở cửa sổ OpenCV (không cần --gui / --headless).

Tùy chọn ArUco / AprilTag:
  --dict aruco_4x4_50        (aruco_4x4_50 | aruco_6x6_50 | apriltag_36h11)
  --target-id 10
  --marker-size 0.12
  --mount front_webcam       (front_webcam | downward)
  --refine <auto>            (none | subpix | contour | apriltag)
  --ref-dist-m <meters>      (khoảng cách thước dây tham chiếu để hiện sai số %)
  --mirror-preview           (chỉ lật preview, không lật trước solvePnP)
  --save                     (ghi lại video .avi vào week7/logs/)
EOF
  exit 0
fi

select_webcam_and_yaml "$CAM" "$CALIB_PATH" "use"
CAM="$SELECTED_CAM_INDEX"
CALIB_PATH="$SELECTED_CALIB_YAML"

cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" --target wing_vision_app -j"$(nproc)" >/dev/null

REFINE_ARGS=()
if [[ -n "$REFINE" ]]; then
  REFINE_ARGS+=(--refine "$REFINE")
fi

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

echo "[WEBCAM TEST] Chạy wing_vision_app (cam=$CAM, dict=$DICT, target_id=$TARGET_ID, size=${MARKER_SIZE}m, mount=$MOUNT)"
setsid "$BIN_PATH" \
  --source webcam \
  --vision-only \
  --cam "$CAM" \
  --calib "$CALIB_PATH" \
  --dict "$DICT" \
  --target-id "$TARGET_ID" \
  --marker-size "$MARKER_SIZE" \
  --mount "$MOUNT" \
  "${REFINE_ARGS[@]}" \
  "${EXTRA_ARGS[@]}" &
CHILD_PID=$!

RC=0
wait "$CHILD_PID" || RC=$?
CHILD_PID=""
exit "$RC"
