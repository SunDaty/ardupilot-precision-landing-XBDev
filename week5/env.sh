#!/usr/bin/env bash
# =============================================================================
# env.sh — Thiết lập biến môi trường cho dự án Tuần 5 (Precision Landing Synthetic)
# Sử dụng: source /home/nxd/INTERN_TERM/week5/env.sh
# =============================================================================

export WEEK5_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ARDUPILOT_DIR="$HOME/ardupilot"

# Đưa mavproxy.py (~/.local/bin) vào PATH
export PATH="$HOME/.local/bin:$PATH"
