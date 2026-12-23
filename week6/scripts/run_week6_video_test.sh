#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"

APP_DIR="$WEEK6_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/week6_precland_app"
GEN_BIN="$BUILD_DIR/generate_precland_assets"
CFG_YAML="$WEEK6_ROOT/config/camera_and_tag.yaml"
VIDEO_FILE="$WEEK6_ROOT/data/sample_apriltag_test.avi"
LOG_DIR="$WEEK6_ROOT/logs"
SNAPSHOT="$LOG_DIR/week6_video_overlay.png"

mkdir -p "$LOG_DIR"

cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" -j"$(nproc)" >/dev/null

if [[ ! -f "$VIDEO_FILE" ]]; then
  "$GEN_BIN" "$WEEK6_ROOT"
fi

EXTRA_ARGS=()
if [[ "${1:-}" == "--gui" ]]; then
  EXTRA_ARGS+=(--gui)
fi

echo "[WEEK 6A] Chạy kiểm thử OpenCV AprilTag 36h11 + lọc sai ID + solvePnP trên video mẫu..."
"$BIN_PATH" \
  --mode video \
  --case-name week6a_video_sample \
  --vision-config "$CFG_YAML" \
  --video-file "$VIDEO_FILE" \
  --save-snapshot "$SNAPSHOT" \
  "${EXTRA_ARGS[@]}" \
  --log-file "$LOG_DIR/week6a_video_test.log"
