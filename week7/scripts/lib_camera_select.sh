#!/usr/bin/env bash
# =============================================================================
# lib_camera_select.sh — Bộ chọn camera USB thông minh (không cần nhớ cờ CLI)
#   - Lọc qua V4L2 VIDIOC_QUERYCAP để CHỈ hiển thị node chụp ảnh thật
#     (loại bỏ node metadata UVC như /dev/video1, /dev/video3).
#   - Chỉ có 1 camera thật -> mở thẳng không hỏi.
#   - Có >= 2 camera thật -> hiện menu chọn số [1, 2...] (nhớ cam dùng gần nhất).
#   - Tự tách file YAML calib theo TÊN MODEL camera:
#       integrated_camera -> config/webcam_calib.yaml (giữ nguyên file cam laptop cũ)
#       <other_model>     -> config/webcam_calib_<slug>.yaml
# =============================================================================

_wsl_usbipd_hint() {
  if grep -qi "microsoft" /proc/version 2>/dev/null; then
    cat >&2 <<'EOF'

[HƯỚNG DẪN WSL2 — GẮN WEBCAM LAPTOP / CAMERA USB BẰNG usbipd]
Mở PowerShell (Run as Administrator) trên Windows và chạy:
  1. usbipd list
  2. usbipd bind --busid <BUSID_CAMERA>
  3. usbipd attach --wsl --busid <BUSID_CAMERA>

Sau đó quay lại WSL2 kiểm tra:
  ls -la /dev/video*
Nếu gặp lỗi quyền truy cập (0600 root:root):
  sudo chgrp video /dev/video* && sudo chmod 660 /dev/video*
EOF
  fi
}

# Sử dụng: select_webcam_and_yaml "<user_cam_or_empty>" "<user_yaml_or_empty>" "<calib|use>"
# Xuất biến: SELECTED_CAM_INDEX, SELECTED_CAM_DEV, SELECTED_CAM_NAME, SELECTED_CAM_SLUG, SELECTED_CALIB_YAML
select_webcam_and_yaml() {
  local user_cam="${1:-}"
  local user_yaml="${2:-}"
  local mode="${3:-use}"
  local last_cam_file="$WING_PROJECT_ROOT/config/.last_camera"

  local probe_output
  probe_output="$(python3 - <<'PY'
import errno, fcntl, glob, os, re, struct, sys

VIDIOC_QUERYCAP = 0x80685600
VIDIOC_ENUM_FMT = 0xC0405602
V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_DEVICE_CAPS = 0x80000000

devs = sorted(glob.glob('/dev/video*'), key=lambda p: int(p.replace('/dev/video', '')) if p.replace('/dev/video','').isdigit() else 9999)
if not devs:
    print("NO_DEVICES")
    sys.exit(0)

found_any_perm_err = False
cams = []
for dev in devs:
    suffix = dev.replace('/dev/video', '')
    if not suffix.isdigit():
        continue
    idx = int(suffix)
    sys_name_path = f'/sys/class/video4linux/video{idx}/name'
    fallback_name = f'Camera {idx}'
    if os.path.exists(sys_name_path):
        try:
            fallback_name = open(sys_name_path, 'r', encoding='utf-8', errors='ignore').read().strip() or fallback_name
        except OSError:
            pass
    rw_ok = os.access(dev, os.R_OK | os.W_OK)
    if not rw_ok:
        found_any_perm_err = True
        cams.append((idx, dev, fallback_name, '?', 'NO_PERM'))
        continue
    try:
        fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
    except OSError as e:
        if e.errno in (errno.EACCES, errno.EPERM):
            found_any_perm_err = True
            cams.append((idx, dev, fallback_name, '?', 'NO_PERM'))
        continue
    try:
        buf = bytearray(104)
        fcntl.ioctl(fd, VIDIOC_QUERYCAP, buf)
        card = buf[16:48].split(b'\x00', 1)[0].decode('utf-8', 'ignore').strip() or fallback_name
        caps, dev_caps = struct.unpack_from('II', buf, 84)
        eff = dev_caps if (caps & V4L2_CAP_DEVICE_CAPS) else caps
        if not (eff & V4L2_CAP_VIDEO_CAPTURE):
            continue  # bỏ qua node metadata UVC
        fmts = []
        fidx = 0
        while fidx < 16:
            fbuf = bytearray(64)
            struct.pack_into('II', fbuf, 0, fidx, V4L2_BUF_TYPE_VIDEO_CAPTURE)
            try:
                fcntl.ioctl(fd, VIDIOC_ENUM_FMT, fbuf)
            except OSError:
                break
            fcc = fbuf[44:48].decode('ascii', 'ignore').strip()
            if fcc and fcc not in fmts:
                fmts.append(fcc)
            fidx += 1
        fmt_str = ','.join(fmts) if fmts else 'UNKNOWN'
        cams.append((idx, dev, card, fmt_str, 'OK'))
    except OSError:
        continue
    finally:
        os.close(fd)

if not cams:
    print("NO_CAPTURE_DEVICES")
    sys.exit(0)

# Lọc bỏ node chỉ hỗ trợ H264 (ví dụ /dev/video2 trên Arducam 0c45:6366) nếu đã có node MJPG/YUYV
has_standard_fmt = any(
    perm != 'OK' or any(f != 'H264' for f in fmts.split(','))
    for _, _, _, fmts, perm in cams
)
if has_standard_fmt:
    cams = [
        c for c in cams
        if c[4] != 'OK' or any(f != 'H264' for f in c[3].split(','))
    ]

# Nếu có ít nhất 1 thiết bị OK, ẩn các node NO_PERM chưa xác minh chỉ khi không cần báo lỗi
for idx, dev, card, fmts, perm in cams:
    base_name = card.split(':', 1)[0].strip() or card
    slug = re.sub(r'[^a-z0-9]+', '_', base_name.lower()).strip('_') or f'cam_{idx}'
    clean_card = card.replace('|', '/')
    print(f"CAM|{idx}|{dev}|{clean_card}|{slug}|{fmts}|{perm}")
PY
)"

  if [[ "$probe_output" == "NO_DEVICES" ]]; then
    echo "[ERROR] Không tìm thấy thiết bị webcam nào tại /dev/video*!" >&2
    _wsl_usbipd_hint
    return 1
  fi
  if [[ "$probe_output" == "NO_CAPTURE_DEVICES" || -z "$probe_output" ]]; then
    echo "[ERROR] Có node /dev/video* nhưng không tìm thấy camera hỗ trợ chụp ảnh (V4L2_CAP_VIDEO_CAPTURE)." >&2
    _wsl_usbipd_hint
    return 1
  fi

  local -a c_idx=() c_dev=() c_name=() c_slug=() c_fmt=() c_perm=()
  while IFS='|' read -r tag idx dev name slug fmt perm; do
    [[ "$tag" == "CAM" ]] || continue
    c_idx+=("$idx")
    c_dev+=("$dev")
    c_name+=("$name")
    c_slug+=("$slug")
    c_fmt+=("$fmt")
    c_perm+=("$perm")
  done <<< "$probe_output"

  local count="${#c_idx[@]}"
  if [[ "$count" -eq 0 ]]; then
    echo "[ERROR] Không tìm thấy camera khả dụng." >&2
    return 1
  fi

  local chosen=-1

  if [[ -n "$user_cam" ]]; then
    local i
    for ((i = 0; i < count; ++i)); do
      if [[ "${c_idx[$i]}" == "$user_cam" ]]; then
        chosen="$i"
        break
      fi
    done
    if [[ "$chosen" -lt 0 ]]; then
      echo "[ERROR] Không tìm thấy camera capture ứng với --cam $user_cam!" >&2
      echo "[INFO] Các camera khả dụng:" >&2
      for ((i = 0; i < count; ++i)); do
        echo "  /dev/video${c_idx[$i]} | ${c_name[$i]} | ${c_fmt[$i]} | ${c_perm[$i]}" >&2
      done
      return 1
    fi
  elif [[ "$count" -eq 1 ]]; then
    chosen=0
    echo "[INFO] Tự động chọn camera duy nhất: ${c_dev[0]} (${c_name[0]}, ${c_fmt[0]})"
  else
    local last_slug=""
    if [[ -f "$last_cam_file" ]]; then
      last_slug="$(tr -d '[:space:]' < "$last_cam_file" 2>/dev/null || true)"
    fi
    local default_num=1
    local i
    for ((i = 0; i < count; ++i)); do
      if [[ -n "$last_slug" && "${c_slug[$i]}" == "$last_slug" ]]; then
        default_num=$((i + 1))
        break
      fi
    done

    echo ""
    echo "[CAMERA] Phát hiện ${count} camera khả dụng:"
    for ((i = 0; i < count; ++i)); do
      printf "  [%d] %-11s | %-30s | %-10s | %s\n" \
        "$((i + 1))" "${c_dev[$i]}" "${c_name[$i]}" "${c_fmt[$i]}" "${c_perm[$i]}"
    done

    if [[ -t 0 ]]; then
      local pick=""
      while true; do
        read -r -p "Chọn camera [1-${count}] (Enter = mặc định ${default_num}): " pick
        if [[ -z "$pick" ]]; then
          chosen=$((default_num - 1))
          break
        fi
        if [[ "$pick" =~ ^[0-9]+$ ]] && (( pick >= 1 && pick <= count )); then
          chosen=$((pick - 1))
          break
        fi
        echo "[WARN] Vui lòng nhập số từ 1 đến ${count}."
      done
    else
      chosen=$((default_num - 1))
      echo "[INFO] Stdin không tương tác -> tự chọn mặc định [${default_num}]: ${c_dev[$chosen]}"
    fi
  fi

  SELECTED_CAM_INDEX="${c_idx[$chosen]}"
  SELECTED_CAM_DEV="${c_dev[$chosen]}"
  SELECTED_CAM_NAME="${c_name[$chosen]}"
  SELECTED_CAM_SLUG="${c_slug[$chosen]}"

  if [[ "${c_perm[$chosen]}" == "NO_PERM" || ! -r "$SELECTED_CAM_DEV" || ! -w "$SELECTED_CAM_DEV" ]]; then
    echo "[ERROR] Không có quyền đọc/ghi $SELECTED_CAM_DEV (thường do WSL2 tạo quyền 0600 root:root)!" >&2
    echo "[FIX]   Chạy lệnh sau rồi thử lại:" >&2
    echo "        sudo chgrp video /dev/video* && sudo chmod 660 /dev/video*" >&2
    return 1
  fi

  # Nhớ lựa chọn model camera gần nhất
  mkdir -p "$WING_PROJECT_ROOT/config"
  printf "%s\n" "$SELECTED_CAM_SLUG" > "$last_cam_file" 2>/dev/null || true

  # Tự tách file calib YAML theo tên model camera (giữ webcam_calib.yaml cho cam laptop cũ)
  if [[ -n "$user_yaml" ]]; then
    SELECTED_CALIB_YAML="$user_yaml"
  elif [[ "$SELECTED_CAM_SLUG" == "integrated_camera" ]]; then
    SELECTED_CALIB_YAML="$WING_PROJECT_ROOT/config/webcam_calib.yaml"
  else
    SELECTED_CALIB_YAML="$WING_PROJECT_ROOT/config/webcam_calib_${SELECTED_CAM_SLUG}.yaml"
  fi

  export SELECTED_CAM_INDEX SELECTED_CAM_DEV SELECTED_CAM_NAME SELECTED_CAM_SLUG SELECTED_CALIB_YAML
  echo "[CAMERA] Đã chọn: $SELECTED_CAM_DEV ($SELECTED_CAM_NAME) -> YAML: $SELECTED_CALIB_YAML"

  if [[ "$mode" == "use" && ! -f "$SELECTED_CALIB_YAML" ]]; then
    echo "[ERROR] Camera '$SELECTED_CAM_NAME' chưa có file hiệu chuẩn: $SELECTED_CALIB_YAML" >&2
    echo "[INFO] Hãy chạy lệnh sau và chọn đúng camera này để hiệu chuẩn:" >&2
    echo "       $WING_PROJECT_ROOT/scripts/run_webcam_calib.sh" >&2
    return 1
  fi

  # Tự tắt uvcvideo nodrop=1 nếu có sudo không mật khẩu; ngược lại cảnh báo rõ ràng
  local nodrop_file="/sys/module/uvcvideo/parameters/nodrop"
  if [[ -r "$nodrop_file" ]]; then
    local nodrop_val
    nodrop_val="$(tr -d '[:space:]' < "$nodrop_file" 2>/dev/null || true)"
    if [[ "$nodrop_val" == "1" || "$nodrop_val" == "Y" || "$nodrop_val" == "y" ]]; then
      if sudo -n true 2>/dev/null; then
        echo 0 | sudo -n tee "$nodrop_file" >/dev/null && \
          echo "[INFO] Đã tự chuyển uvcvideo nodrop=0."
      else
        echo "[WARN] Kernel WSL2 đang bật uvcvideo nodrop=1 (dễ lọt nửa khung hình lỗi). Chạy 1 lần: echo 0 | sudo tee /sys/module/uvcvideo/parameters/nodrop" >&2
      fi
    fi
  fi
  return 0
}
