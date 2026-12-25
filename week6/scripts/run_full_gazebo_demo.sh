#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../env.sh"

APP_DIR="$WEEK6_ROOT/app"
BUILD_DIR="$APP_DIR/build"
BIN_PATH="$BUILD_DIR/week6_precland_app"
GEN_BIN="$BUILD_DIR/generate_precland_assets"

PARM_BASE="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm"
PARM_GZ="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm"
START_LOC="-35.363262,149.165237,584,0"

CFG_5M="$WEEK6_ROOT/config/camera_and_tag.yaml"
WORLD_5M="$WEEK6_ROOT/worlds/precision_landing_world.sdf"
PARM_5M="$WEEK6_ROOT/config/sitl_plnd_gazebo.parm"

CFG_25M="$WEEK6_ROOT/config/camera_and_multiscale_tag.yaml"
WORLD_25M="$WEEK6_ROOT/worlds/precision_landing_25m_world.sdf"
PARM_25M="$WEEK6_ROOT/config/sitl_plnd_gazebo_25m.parm"

LOG_DIR="$WEEK6_ROOT/logs"
CSV_SUITE="$LOG_DIR/week6_acceptance_summary.csv"
CSV_25M="$LOG_DIR/week6_25m_runs.csv"
CSV_5M="$LOG_DIR/week6_5m_runs.csv"

mkdir -p "$LOG_DIR"

# Phân tích tham số thống nhất (luôn random vị trí; bắt buộc chọn --tag-yaw mỗi lần chạy)
IS_LOST=0
ALT_ARG="25"
SEED=""
TAG_YAW=""
YAW_ALIGN_ALT=""
HEADLESS=0
RUN_SUITE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --suite) RUN_SUITE=1; shift ;;
    --lost) IS_LOST=1; shift ;;
    --headless) HEADLESS=1; shift ;;
    --alt)
      [[ $# -ge 2 ]] || { echo "[ERROR] Thiếu giá trị cho --alt" >&2; exit 1; }
      ALT_ARG="$2"; shift 2 ;;
    --seed)
      [[ $# -ge 2 ]] || { echo "[ERROR] Thiếu giá trị cho --seed" >&2; exit 1; }
      SEED="$2"; shift 2 ;;
    --tag-yaw)
      [[ $# -ge 2 ]] || { echo "[ERROR] Thiếu giá trị cho --tag-yaw" >&2; exit 1; }
      TAG_YAW="$2"; shift 2 ;;
    --yaw-align-alt)
      [[ $# -ge 2 ]] || { echo "[ERROR] Thiếu giá trị cho --yaw-align-alt" >&2; exit 1; }
      YAW_ALIGN_ALT="$2"; shift 2 ;;
    -h|--help)
      echo "Cách dùng:"
      echo "  $0 --tag-yaw <độ> [--alt 25|5] [--seed N] [--yaw-align-alt M] [--lost] [--headless]"
      echo "  $0 --suite   # Bộ 4 ca nghiệm thu 5 m chuẩn (xuất week6_acceptance_summary.csv)"
      echo "Lưu ý: Mọi lần chạy thường LUÔN chọn vị trí xuất phát ngẫu nhiên (đã bỏ các cờ pos1/pos2/pos3/pos4/random)."
      echo "  --tag-yaw DEG       : (BẮT BUỘC) Góc xoay cụm bàn đáp (vd: 0, 30, -45, 90, 180; hỏi trực tiếp nếu mở terminal)"
      echo "  --alt M             : Độ cao bay (mặc định 25 m đa tỉ lệ; <10 m dùng thế giới 5 m đơn cấp)"
      echo "  --seed N            : Cố định hạt giống random để tái lập vị trí xuất phát"
      echo "  --yaw-align-alt M   : Độ cao khóa Yaw theo tag (<0 tắt, 0 khóa ngay trước LAND, >0 mặc định 5.0 m)"
      echo "  --lost              : Bật kịch bản mất tag giữa chừng (PLND_STRICT=1)"
      echo "  --headless          : Chạy Gazebo không mở GUI"
      exit 0
      ;;
    pos1|pos2|pos3|pos4|random)
      echo "[ERROR] Đã bỏ tham số '$1'. Mọi lần chạy thường luôn chọn vị trí xuất phát random (dùng --seed N để tái lập)." >&2
      echo "        Chạy: $0 --tag-yaw <độ> [--alt 25|5] [--seed N] [--headless]" >&2
      exit 1
      ;;
    lost)
      echo "[ERROR] Dùng cờ '--lost' thay vì tham số vị trí 'lost'." >&2
      exit 1
      ;;
    *)
      echo "[ERROR] Tham số không hợp lệ: '$1'. Xem '$0 --help'." >&2
      exit 1
      ;;
  esac
done

if [[ "$RUN_SUITE" -eq 0 ]]; then
  if [[ -z "$TAG_YAW" && -t 0 ]]; then
    read -rp "Nhập góc Yaw của AprilTag (độ, vd 0, 30, -45, 90, 180): " TAG_YAW
  fi
  if [[ -z "$TAG_YAW" ]]; then
    echo "[ERROR] Bắt buộc phải chọn góc xoay AprilTag mỗi lần chạy bằng --tag-yaw <độ> (vd: --tag-yaw 30 hoặc --tag-yaw -45)!" >&2
    exit 1
  fi
  if ! python3 -c "import math, sys; v=float(sys.argv[1]); assert math.isfinite(v)" "$TAG_YAW" 2>/dev/null; then
    echo "[ERROR] Giá trị --tag-yaw không hợp lệ: '$TAG_YAW' (phải là số thực hữu hạn, vd: 0, 30, -45, 90, 180)." >&2
    exit 1
  fi
fi

cmake -S "$APP_DIR" -B "$BUILD_DIR" >/dev/null
cmake --build "$BUILD_DIR" -j"$(nproc)" >/dev/null

if [[ ! -f "$WEEK6_ROOT/models/aruco_landing_pad/materials/textures/apriltag_36h11_id0.png" || \
      ! -f "$WEEK6_ROOT/models/aruco_coarse_tag_id1/materials/textures/apriltag_36h11_id1.png" ]]; then
  "$GEN_BIN" "$WEEK6_ROOT"
fi

stop_sim_stack() {
  pkill -TERM -f "[g]z sim" 2>/dev/null || true
  pkill -TERM -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
  pkill -KILL -f "[g]z sim" 2>/dev/null || true
  pkill -KILL -f "[a]rducopter.*--model JSON" 2>/dev/null || true
  sleep 1
}

GZ_PID=""
SITL_PID=""
cleanup_gz() {
  if [[ -n "${SITL_PID:-}" ]]; then
    kill -TERM "$SITL_PID" 2>/dev/null || true
  fi
  if [[ -n "${GZ_PID:-}" ]]; then
    kill -TERM -- -"$GZ_PID" 2>/dev/null || true
  fi
  sleep 1
  if [[ -n "${SITL_PID:-}" ]]; then
    kill -KILL "$SITL_PID" 2>/dev/null || true
    wait "$SITL_PID" 2>/dev/null || true
  fi
  if [[ -n "${GZ_PID:-}" ]]; then
    kill -KILL -- -"$GZ_PID" 2>/dev/null || true
    wait "$GZ_PID" 2>/dev/null || true
  fi
  stop_sim_stack
}

run_single_gazebo_case() {
  local CASE_NAME="$1"
  local START_N="$2"
  local START_E="$3"
  local ALT="$4"
  local CUT_ALT="$5"
  local STRICT_VAL="$6"
  local HEADLESS_FLAG="$7"    # 1 = headless | 0 = gui
  local SNAPSHOT_PATH="$8"    # optional
  local OUT_CSV="$9"
  local WORLD_FILE="${10}"
  local PARM_PLND="${11}"
  local CFG_YAML="${12}"
  local STAGE_TIMEOUT="${13}"
  local YAW_ALIGN_ALT="${14:--1.0}"
  local TAG_YAW_LBL="${15:-default}"

  stop_sim_stack
  trap cleanup_gz EXIT

  local WORK_DIR="$LOG_DIR/sitl_work_${CASE_NAME}"
  rm -rf "$WORK_DIR"
  mkdir -p "$WORK_DIR"

  local GZ_FLAGS="-r"
  local APP_UI_ARGS=(--gui)
  local UI_LABEL="GUI"
  if [[ "$HEADLESS_FLAG" -eq 1 ]]; then
    GZ_FLAGS="-s -r"
    APP_UI_ARGS=()
    UI_LABEL="HEADLESS"
  fi

  echo ""
  echo "=========================================================================="
  echo " [GAZEBO ${UI_LABEL}] CASE: $CASE_NAME | Start=(N=${START_N}m, E=${START_E}m, Alt=${ALT}m) | Cut=${CUT_ALT}m | TagYaw=${TAG_YAW_LBL} deg | YawAlignAlt=${YAW_ALIGN_ALT} m"
  echo "=========================================================================="

  setsid gz sim $GZ_FLAGS -v3 "$WORLD_FILE" >"$LOG_DIR/gz_${CASE_NAME}.log" 2>&1 &
  GZ_PID=$!
  sleep 4

  (
    cd "$WORK_DIR"
    exec "$ARDUPILOT_DIR/build/sitl/bin/arducopter" \
      -I0 \
      --model JSON \
      --home "$START_LOC" \
      --defaults "$PARM_BASE,$PARM_GZ,$PARM_PLND" \
      --serial0 "udpclient:127.0.0.1:14551"
  ) >"$LOG_DIR/sitl_${CASE_NAME}.log" 2>&1 &
  SITL_PID=$!

  local RC=0
  local EXTRA_ARGS=("${APP_UI_ARGS[@]}")
  if [[ -n "$SNAPSHOT_PATH" ]]; then
    EXTRA_ARGS+=(--save-snapshot "$SNAPSHOT_PATH")
  fi

  "$BIN_PATH" \
    --mode gazebo \
    --case-name "$CASE_NAME" \
    --port 14551 \
    --alt "$ALT" \
    --start-north "$START_N" \
    --start-east "$START_E" \
    --cut-target-alt "$CUT_ALT" \
    --plnd-strict "$STRICT_VAL" \
    --yaw-align-alt "$YAW_ALIGN_ALT" \
    --vision-config "$CFG_YAML" \
    --stage-timeout "$STAGE_TIMEOUT" \
    "${EXTRA_ARGS[@]}" \
    --log-file "$LOG_DIR/${CASE_NAME}.log" \
    --csv-summary "$OUT_CSV" || RC=$?

  cleanup_gz
  GZ_PID=""
  SITL_PID=""
  trap - EXIT
  return "$RC"
}

prepare_rotated_world() {
  local SRC_WORLD="$1"
  local DST_WORLD="$2"
  local YAW_DEG="$3"
  python3 - "$SRC_WORLD" "$DST_WORLD" "$YAW_DEG" <<'PY'
import math, re, sys
src, dst, yaw_str = sys.argv[1], sys.argv[2], sys.argv[3]
yaw = float(yaw_str)
rad = math.radians(yaw)
with open(src, "r", encoding="utf-8") as f:
    text = f.read()

def replace_include_pose(xml: str, model_uri: str, pose_val: str) -> str:
    pattern = rf'(<include>\s*<uri>{re.escape(model_uri)}</uri>\s*)<pose[^>]*>[^<]*</pose>'
    new_xml, count = re.subn(pattern, rf'\1<pose degrees="true">{pose_val}</pose>', xml, count=1)
    if count != 1:
        raise RuntimeError(f"Could not find include block for {model_uri} in {src}")
    return new_xml

text = replace_include_pose(text, "model://aruco_landing_pad", f"0 0 0 0 0 {yaw:.2f}")
if "model://aruco_coarse_tag_id1" in text:
    x1 = -1.30 * math.cos(rad)
    y1 = -1.30 * math.sin(rad)
    text = replace_include_pose(text, "model://aruco_coarse_tag_id1", f"{x1:.6f} {y1:.6f} 0 0 0 {yaw:.2f}")

with open(dst, "w", encoding="utf-8") as f:
    f.write(text)
PY
}

if [[ "$RUN_SUITE" -eq 1 ]]; then
  rm -f "$CSV_SUITE"
  run_single_gazebo_case "week6_gz_pos1_se"           -1.8  1.5 5.0 -1.0 1 1 ""                                "$CSV_SUITE" "$WORLD_5M" "$PARM_5M" "$CFG_5M" 150 -1.0 "30"
  run_single_gazebo_case "week6_gz_pos2_nw"            1.8 -1.6 5.0 -1.0 1 1 ""                                "$CSV_SUITE" "$WORLD_5M" "$PARM_5M" "$CFG_5M" 150 -1.0 "30"
  run_single_gazebo_case "week6_gz_pos3_ne_distractor" 1.6  1.5 5.0 -1.0 1 1 "$LOG_DIR/week6_gazebo_overlay.png" "$CSV_SUITE" "$WORLD_5M" "$PARM_5M" "$CFG_5M" 150 -1.0 "30"
  run_single_gazebo_case "week6_gz_lost_tag"          -1.5  1.0 5.2  3.2 1 1 ""                                "$CSV_SUITE" "$WORLD_5M" "$PARM_5M" "$CFG_5M" 150 -1.0 "30"
  echo ""
  echo "=== BẢNG TỔNG HỢP NGHIỆM THU TUẦN 6 ($CSV_SUITE) ==="
  cat "$CSV_SUITE"
  exit 0
fi

# Chọn cấu hình 25 m (đa tỉ lệ) hay 5 m (đơn cấp)
IS_HIGH="$(python3 -c "print(1 if float('$ALT_ARG') >= 10.0 else 0)")"
if [[ "$IS_HIGH" -eq 1 ]]; then
  USE_WORLD="$WORLD_25M"
  USE_PARM="$PARM_25M"
  USE_CFG="$CFG_25M"
  USE_CSV="$CSV_25M"
  USE_SNAPSHOT="$LOG_DIR/week6_25m_overlay.png"
  USE_TIMEOUT=210
  ALT_TAG="25m"
else
  USE_WORLD="$WORLD_5M"
  USE_PARM="$PARM_5M"
  USE_CFG="$CFG_5M"
  USE_CSV="$CSV_5M"
  USE_SNAPSHOT="$LOG_DIR/week6_gazebo_overlay.png"
  USE_TIMEOUT=150
  ALT_TAG="5m"
fi

PREFIX=""
if [[ "$IS_LOST" -eq 1 ]]; then
  SELECTED="lost"
else
  if [[ -z "$SEED" ]]; then
    SEED="$(date +%s)"
  fi
  if [[ "$IS_HIGH" -eq 1 ]]; then
    SELECTED="$(python3 -c "import random; r=random.Random(int('$SEED')); print(r.choice(['pos1','pos2','pos3','pos4']))")"
  else
    SELECTED="$(python3 -c "import random; r=random.Random(int('$SEED')); print(r.choice(['pos1','pos2','pos3']))")"
  fi
  PREFIX="rand_${SEED}_"
  echo "[RANDOM] ALT=${ALT_ARG}m | TAG_YAW=${TAG_YAW} deg | SEED=${SEED} -> chọn '${SELECTED}' (tái lập: $0 --alt ${ALT_ARG} --tag-yaw ${TAG_YAW} --seed ${SEED})"
fi

CUT_ALT="-1.0"
RUN_ALT="$ALT_ARG"

if [[ "$IS_HIGH" -eq 1 ]]; then
  # Tỉ lệ độ lệch ~28% H (tại 25 m => ±7.0 m, cách tâm ~9.9 m, nằm gọn trong FOV 800x600)
  OFF_N="$(python3 -c "print(f'{0.28 * float(\"$ALT_ARG\"):.2f}')")"
  OFF_E_WIDE="$(python3 -c "print(f'{0.28 * float(\"$ALT_ARG\"):.2f}')")"
  OFF_E_WEST="$(python3 -c "print(f'{0.26 * float(\"$ALT_ARG\"):.2f}')")"
  case "$SELECTED" in
    pos1) START_N="-${OFF_N}"; START_E="${OFF_E_WIDE}"; CASE_SUFFIX="pos1_se" ;;
    pos2) START_N="${OFF_N}";  START_E="-${OFF_E_WEST}"; CASE_SUFFIX="pos2_nw" ;;
    pos3) START_N="${OFF_N}";  START_E="${OFF_E_WIDE}"; CASE_SUFFIX="pos3_ne" ;;
    pos4) START_N="-${OFF_N}"; START_E="-${OFF_E_WEST}"; CASE_SUFFIX="pos4_sw" ;;
    lost)
      START_N="$(python3 -c "print(f'{-0.24 * float(\"$ALT_ARG\"):.2f}')")"
      START_E="$(python3 -c "print(f'{0.20 * float(\"$ALT_ARG\"):.2f}')")"
      CUT_ALT="10.0"
      CASE_SUFFIX="lost_tag"
      ;;
    *)
      echo "Ca không hợp lệ: '$SELECTED' (hỗ trợ: random | pos1 | pos2 | pos3 | pos4 | lost)"
      exit 1
      ;;
  esac
else
  case "$SELECTED" in
    pos1) START_N="-1.8"; START_E="1.5";  CASE_SUFFIX="pos1_se" ;;
    pos2) START_N="1.8";  START_E="-1.6"; CASE_SUFFIX="pos2_nw" ;;
    pos3) START_N="1.6";  START_E="1.5";  CASE_SUFFIX="pos3_ne_distractor" ;;
    lost) START_N="-1.5"; START_E="1.0";  RUN_ALT="5.2"; CUT_ALT="3.2"; CASE_SUFFIX="lost_tag" ;;
    *)
      echo "Ca không hợp lệ: '$SELECTED' (hỗ trợ: random | pos1 | pos2 | pos3 | lost)"
      exit 1
      ;;
  esac
fi

if [[ -z "$YAW_ALIGN_ALT" ]]; then
  if [[ "$SELECTED" == "lost" ]]; then
    YAW_ALIGN_ALT="-1.0"
  else
    YAW_ALIGN_ALT="5.0"
  fi
fi

YAW_SAFE="${TAG_YAW//-/m}"
ACTIVE_WORLD="$LOG_DIR/world_active_${ALT_TAG}_yaw${YAW_SAFE}.sdf"
prepare_rotated_world "$USE_WORLD" "$ACTIVE_WORLD" "$TAG_YAW"

FINAL_CASE_NAME="week6_${ALT_TAG}_${PREFIX}${CASE_SUFFIX}_yaw${YAW_SAFE}"
run_single_gazebo_case "$FINAL_CASE_NAME" "$START_N" "$START_E" "$RUN_ALT" "$CUT_ALT" 1 "$HEADLESS" "$USE_SNAPSHOT" "$USE_CSV" "$ACTIVE_WORLD" "$USE_PARM" "$USE_CFG" "$USE_TIMEOUT" "$YAW_ALIGN_ALT" "$TAG_YAW"
