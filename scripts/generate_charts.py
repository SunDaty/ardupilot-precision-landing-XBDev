#!/usr/bin/env python3
"""Generate engineering charts from canonical CSV summaries and flight logs.

Outputs (saved under img/charts/):
  1. week3_guid_timeout.png          — Week 3 velocity stream & GUID_TIMEOUT auto-braking
  2. week5_body_frd_trajectories.png — Week 5B 2D (E, N) convergence across 4 BODY_FRD offsets
  3. week5_plnd_strict_altitude.png  — Week 5B Alt(t) comparing PLND_STRICT = 0, 1, 2
  4. week5_6_accuracy_summary.png    — Week 6 Gazebo 2D convergence + Week 5–6 e_xy bar chart
"""

from __future__ import annotations

import csv
import re
from datetime import datetime
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "img" / "charts"

WEEK3_LOG = ROOT / "week3" / "logs" / "qt_mavlink_sample.log"
WEEK5_LOG_DIR = ROOT / "week5" / "logs"
WEEK5_CSV = WEEK5_LOG_DIR / "week5_summary.csv"
WEEK6_LOG_DIR = ROOT / "week6" / "logs"
WEEK6_CSV = WEEK6_LOG_DIR / "week6_acceptance_summary.csv"
WEEK6_25M_CSV = WEEK6_LOG_DIR / "week6_25m_runs.csv"

plt.rcParams.update(
    {
        "font.family": "DejaVu Sans",
        "axes.titlesize": 12.5,
        "axes.titleweight": "bold",
        "axes.labelsize": 10.5,
        "xtick.labelsize": 9.5,
        "ytick.labelsize": 9.5,
        "legend.fontsize": 8.8,
        "figure.facecolor": "white",
        "axes.facecolor": "#fafafa",
        "axes.edgecolor": "#cccccc",
        "grid.color": "#cccccc",
        "grid.alpha": 0.4,
        "grid.linestyle": "--",
    }
)

TS_RE = re.compile(r"^\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})\]")
TRACK_RE = re.compile(
    r"\[TRACK\]\s+\[Mode=([A-Z_]+)[^\]]*\]\s+NED=\((-?[0-9.]+),\s*(-?[0-9.]+),\s*Alt=(-?[0-9.]+)\s*m\)"
)
W3_RE = re.compile(
    r"\[(VEL STREAM|STOPPED VEL)\s+t=\+([0-9.]+)s\].*?Vy=(-?[0-9.]+).*?SpeedXY=([0-9.]+)"
)
W3_BRAKE_RE = re.compile(
    r"t=\+([0-9.]+)\s*s.*?SpeedXY=([0-9.]+)\s*m/s"
)


def parse_timestamp(line: str) -> datetime | None:
    m = TS_RE.match(line)
    if not m:
        return None
    return datetime.strptime(m.group(1), "%Y-%m-%d %H:%M:%S.%f")


def load_csv_rows(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def parse_track_points(log_path: Path) -> list[dict]:
    pts: list[dict] = []
    with log_path.open("r", encoding="utf-8") as f:
        for line in f:
            m = TRACK_RE.search(line)
            if not m:
                continue
            pts.append(
                {
                    "ts": parse_timestamp(line),
                    "mode": m.group(1),
                    "north": float(m.group(2)),
                    "east": float(m.group(3)),
                    "alt": float(m.group(4)),
                }
            )
    if not pts:
        raise ValueError(f"No [TRACK] lines parsed from {log_path}")
    return pts


def extract_land_segment(pts: list[dict], include_prev_guided: bool = True) -> list[dict]:
    land_idx = [i for i, p in enumerate(pts) if p["mode"] == "LAND"]
    if not land_idx:
        raise ValueError("No Mode=LAND points found")
    first_land = land_idx[0]
    start_idx = first_land - 1 if (include_prev_guided and first_land > 0) else first_land
    return pts[start_idx:]


def parse_week5_events(log_path: Path) -> dict[str, datetime]:
    patterns = {
        "cut": "[CUT_TARGET]",
        "lost": "PrecLand: Target Lost",
        "retry": "PrecLand: Retrying",
        "failsafe": "PrecLand: Failsafe Measures",
    }
    events: dict[str, datetime] = {}
    with log_path.open("r", encoding="utf-8") as f:
        for line in f:
            ts = parse_timestamp(line)
            if ts is None:
                continue
            for key, token in patterns.items():
                if key not in events and token in line:
                    events[key] = ts
    return events


def plot_week3_guid_timeout() -> Path:
    t_vals: list[float] = []
    vy_vals: list[float] = []
    spd_vals: list[float] = []
    brake_pt: tuple[float, float] | None = None

    with WEEK3_LOG.open("r", encoding="utf-8") as f:
        for line in f:
            m = W3_RE.search(line)
            if m:
                phase, t_raw, vy_raw, spd_raw = m.groups()
                t = float(t_raw) if phase == "VEL STREAM" else 5.0 + float(t_raw)
                t_vals.append(t)
                vy_vals.append(float(vy_raw))
                spd_vals.append(float(spd_raw))
                continue
            if "XÁC NHẬN PHANH TỰ ĐỘNG" in line:
                mb = W3_BRAKE_RE.search(line)
                if mb:
                    brake_pt = (5.0 + float(mb.group(1)), float(mb.group(2)))

    if not t_vals:
        raise ValueError(f"No VEL STREAM / STOPPED VEL lines parsed from {WEEK3_LOG}")

    fig, ax = plt.subplots(figsize=(9.6, 4.9))

    ax.axvspan(0.0, 5.0, color="#dbeafe", alpha=0.55, label="Phát vận tốc 10 Hz (0–5 s)")
    ax.axvspan(5.0, 8.0, color="#fef3c7", alpha=0.65, label="Chờ GUID_TIMEOUT = 3.0 s")
    ax.axvspan(8.0, max(t_vals) + 0.3, color="#dcfce7", alpha=0.45, label="Tự phanh & đứng yên")

    ax.axhline(3.0, color="#6b7280", linestyle=":", linewidth=1.4, label="Setpoint Vy = 3.0 m/s")
    ax.axvline(5.0, color="#d97706", linestyle="--", linewidth=1.3)
    ax.axvline(8.0, color="#dc2626", linestyle="--", linewidth=1.3)

    ax.plot(t_vals, spd_vals, color="#0f766e", linewidth=2.0, linestyle="--", marker="s", markersize=3.8, label="SpeedXY (m/s)")
    ax.plot(t_vals, vy_vals, color="#1d4ed8", linewidth=2.2, marker="o", markersize=4.2, label="Vy (m/s)")

    ax.text(5.07, 3.43, "Ngừng gửi\n(t = 5.0 s)", color="#b45309", fontsize=8.4, va="top",
            bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="none", alpha=0.75))
    ax.text(8.07, 3.43, "Hết hạn 3.0 s\n(t = 8.0 s)", color="#b91c1c", fontsize=8.4, va="top",
            bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="none", alpha=0.75))

    if brake_pt is not None:
        bt, bspd = brake_pt
        ax.scatter([bt], [bspd], color="#dc2626", s=65, zorder=6)
        ax.annotate(
            f"Phanh về đứng yên\nt = {bt:.2f} s (+{bt - 5.0:.2f} s)\nSpeedXY = {bspd:.2f} m/s",
            xy=(bt, bspd),
            xytext=(5.25, 1.05),
            fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#dc2626", alpha=0.95),
            arrowprops=dict(arrowstyle="->", color="#dc2626", lw=1.3),
        )

    ax.set_title("Tuần 3 — Luồng vận tốc & cơ chế tự phanh GUID_TIMEOUT (C++/Qt MAVLink 2)")
    ax.set_xlabel("Thời gian từ lúc bắt đầu phát luồng vận tốc (s)")
    ax.set_ylabel("Vận tốc (m/s)")
    ax.set_xlim(0.0, max(t_vals) + 0.35)
    ax.set_ylim(-0.25, 3.60)
    ax.grid(True)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), framealpha=0.95, ncol=3)

    out_path = OUT_DIR / "week3_guid_timeout.png"
    fig.savefig(out_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    return out_path


def plot_week5_body_frd_trajectories() -> Path:
    rows = {r["case_name"]: r for r in load_csv_rows(WEEK5_CSV)}
    cases = [
        ("week5b_dir_forward", "forward (N = -2.5 m)", "#2563eb"),
        ("week5b_dir_backward", "backward (N = +2.5 m)", "#dc2626"),
        ("week5b_dir_right", "right (E = -2.5 m)", "#059669"),
        ("week5b_dir_left", "left (E = +2.5 m)", "#d97706"),
    ]

    fig, ax = plt.subplots(figsize=(6.8, 6.4))

    offset_ring = patches.Circle((0, 0), 2.50, fill=False, edgecolor="#9ca3af", linestyle=":", linewidth=1.3, label="Vòng lệch tâm r = 2.50 m")
    accept_zone = patches.Circle((0, 0), 0.30, facecolor="#86efac", edgecolor="#15803d", alpha=0.45, linewidth=1.3, label="Ngưỡng đạt r = 0.30 m")
    ax.add_patch(offset_ring)
    ax.add_patch(accept_zone)

    for case_name, short_label, color in cases:
        pts = extract_land_segment(parse_track_points(WEEK5_LOG_DIR / f"{case_name}.log"))
        east = [p["east"] for p in pts]
        north = [p["north"] for p in pts]
        err_xy = float(rows[case_name]["final_err_xy_m"])
        ax.plot(east, north, color=color, linewidth=2.2, label=f"{short_label} → e_xy = {err_xy:.3f} m")
        ax.scatter([east[0]], [north[0]], color=color, s=62, zorder=5, edgecolor="white", linewidth=0.9)
        ax.scatter([east[-1]], [north[-1]], color=color, marker="x", s=55, linewidth=1.8, zorder=6)

    ax.scatter([0], [0], color="#111827", marker="+", s=160, linewidth=2.2, zorder=7, label="Tâm bãi đáp (0, 0)")

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-3.0, 3.0)
    ax.set_ylim(-3.0, 3.0)
    ax.set_xlabel("Trục Đông — East (m)")
    ax.set_ylabel("Trục Bắc — North (m)")
    ax.set_title("Tuần 5B — Quỹ đạo hội tụ 2D theo 4 hướng lệch BODY_FRD")
    ax.grid(True)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2, framealpha=0.95)

    out_path = OUT_DIR / "week5_body_frd_trajectories.png"
    fig.savefig(out_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    return out_path


def plot_week5_plnd_strict_altitude() -> Path:
    rows = {r["case_name"]: r for r in load_csv_rows(WEEK5_CSV)}
    cases = [
        ("week5b_cut_strict0", "PLND_STRICT = 0 (Đáp thẳng, e_xy = {e:.3f} m)", "#0284c7", "-"),
        ("week5b_cut_strict1", "PLND_STRICT = 1 (Retry +{c:.2f} m → Đáp, e_xy = {e:.3f} m)", "#16a34a", "-"),
        ("week5b_cut_strict2", "PLND_STRICT = 2 (Retry +{c:.2f} m → Treo {a:.2f} m, e_xy = {e:.3f} m)", "#dc2626", "--"),
    ]

    fig, ax = plt.subplots(figsize=(9.8, 5.2))
    ax.axhline(5.5, color="#6b7280", linestyle=":", linewidth=1.4, label="Ngưỡng cắt luồng target (Alt = 5.5 m)")

    max_t = 0.0
    for case_name, label_tpl, color, ls in cases:
        log_path = WEEK5_LOG_DIR / f"{case_name}.log"
        pts = parse_track_points(log_path)
        land_pts = [p for p in pts if p["mode"] == "LAND"]
        t0 = land_pts[0]["ts"]
        t = [(p["ts"] - t0).total_seconds() for p in land_pts]
        alt = [p["alt"] for p in land_pts]
        max_t = max(max_t, t[-1])

        r = rows[case_name]
        label = label_tpl.format(
            e=float(r["final_err_xy_m"]),
            c=float(r["retry_climb_m"]),
            a=float(r["final_alt_m"]),
        )
        ax.plot(t, alt, color=color, linestyle=ls, linewidth=2.2, label=label)

        events = parse_week5_events(log_path)
        if case_name == "week5b_cut_strict1":
            def alt_at(dt: datetime) -> float:
                rel = (dt - t0).total_seconds()
                return float(np.interp(rel, t, alt))

            if "cut" in events:
                ct = (events["cut"] - t0).total_seconds()
                ca = alt_at(events["cut"])
                ax.scatter([ct], [ca], color="#f59e0b", edgecolor="#111827", s=60, zorder=6)
                ax.annotate(
                    f"Cắt target\n({ct:.1f} s, {ca:.2f} m)",
                    xy=(ct, ca),
                    xytext=(ct - 4.8, ca + 1.5),
                    fontsize=8.2,
                    bbox=dict(boxstyle="round,pad=0.25", fc="#fffbeb", ec="#f59e0b", alpha=0.95),
                    arrowprops=dict(arrowstyle="->", color="#d97706", lw=1.1),
                )
            if "lost" in events:
                lt = (events["lost"] - t0).total_seconds()
                la = alt_at(events["lost"])
                ax.scatter([lt], [la], color="#7c3aed", s=50, zorder=6)
                ax.annotate(
                    f"Target Lost\n({lt:.1f} s)",
                    xy=(lt, la),
                    xytext=(lt - 5.2, la - 1.7),
                    fontsize=8.1,
                    bbox=dict(boxstyle="round,pad=0.25", fc="#f5f3ff", ec="#7c3aed", alpha=0.95),
                    arrowprops=dict(arrowstyle="->", color="#7c3aed", lw=1.1),
                )
            if "retry" in events:
                rt = (events["retry"] - t0).total_seconds()
                ra = alt_at(events["retry"])
                ax.scatter([rt], [ra], color="#16a34a", s=55, zorder=6)
                ax.annotate(
                    f"Retrying\n({rt:.1f} s, leo lên ~7.0 m)",
                    xy=(rt, ra),
                    xytext=(2.3, 1.15),
                    fontsize=8.1,
                    bbox=dict(boxstyle="round,pad=0.25", fc="#f0fdf4", ec="#16a34a", alpha=0.95),
                    arrowprops=dict(arrowstyle="->", color="#16a34a", lw=1.1),
                )
            if "failsafe" in events:
                ft = (events["failsafe"] - t0).total_seconds()
                fa = alt_at(events["failsafe"])
                ax.scatter([ft], [fa], color="#dc2626", marker="D", s=50, zorder=6)
                ax.annotate(
                    f"Failsafe\n({ft:.1f} s)",
                    xy=(ft, fa),
                    xytext=(ft + 3.2, fa + 0.35),
                    fontsize=8.1,
                    bbox=dict(boxstyle="round,pad=0.25", fc="#fef2f2", ec="#dc2626", alpha=0.95),
                    arrowprops=dict(arrowstyle="->", color="#dc2626", lw=1.1),
                )

    ax.set_title("Tuần 5B — So sánh độ cao Alt(t) khi cắt luồng target ở 5.5 m (PLND_STRICT = 0, 1, 2)")
    ax.set_xlabel("Thời gian kể từ khi chuyển sang LAND (s)")
    ax.set_ylabel("Độ cao Alt (m)")
    ax.set_xlim(0.0, max_t + 1.0)
    ax.set_ylim(-0.3, 10.2)
    ax.grid(True)
    ax.legend(loc="upper right", framealpha=0.95)

    out_path = OUT_DIR / "week5_plnd_strict_altitude.png"
    fig.savefig(out_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    return out_path


def plot_week5_6_accuracy_summary() -> Path:
    w5_rows = load_csv_rows(WEEK5_CSV)
    w6_rows = [r for r in load_csv_rows(WEEK6_CSV) if r["case_name"].startswith("week6_gz_")]

    fig, (ax_traj, ax_bar) = plt.subplots(
        1, 2, figsize=(13.8, 5.6), gridspec_kw={"width_ratios": [1.0, 1.25]}
    )

    # Left subplot: Week 6 Gazebo 2D convergence + distractor ID=7
    accept_zone = patches.Circle((0, 0), 0.30, facecolor="#86efac", edgecolor="#15803d", alpha=0.45, linewidth=1.2, label="Ngưỡng r = 0.30 m")
    ax_traj.add_patch(accept_zone)

    gz_cases = [
        ("week6_gz_pos1_se", "pos1_se (-1.8, +1.5)", "#2563eb"),
        ("week6_gz_pos2_nw", "pos2_nw (+1.8, -1.6)", "#059669"),
        ("week6_gz_pos3_ne_distractor", "pos3_ne (+1.6, +1.5)", "#d97706"),
    ]
    w6_map = {r["case_name"]: r for r in w6_rows}
    for case_name, label, color in gz_cases:
        pts = extract_land_segment(parse_track_points(WEEK6_LOG_DIR / f"{case_name}.log"))
        east = [p["east"] for p in pts]
        north = [p["north"] for p in pts]
        err = float(w6_map[case_name]["final_err_xy_m"])
        ax_traj.plot(east, north, color=color, linewidth=2.2, label=f"{label} → {err:.3f} m")
        ax_traj.scatter([east[0]], [north[0]], color=color, s=55, edgecolor="white", linewidth=0.8, zorder=5)

    ax_traj.scatter([0.0], [0.0], color="#111827", marker="s", s=75, zorder=7, label="AprilTag ID=0 (0, 0)")
    ax_traj.scatter([1.2], [1.2], color="#dc2626", marker="X", s=110, zorder=7, label="Tag nhiễu ID=7 (+1.2, +1.2)")

    ax_traj.set_aspect("equal", adjustable="box")
    ax_traj.set_xlim(-2.2, 2.2)
    ax_traj.set_ylim(-2.2, 2.2)
    ax_traj.set_xlabel("Trục Đông — East (m)")
    ax_traj.set_ylabel("Trục Bắc — North (m)")
    ax_traj.set_title("Tuần 6 (Gazebo) — Quỹ đạo hội tụ 2D & Tag nhiễu")
    ax_traj.grid(True)
    ax_traj.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=2, framealpha=0.95, fontsize=8.1)

    # Right subplot: Combined horizontal bar chart of e_xy (Week 5 + canonical Week 6)
    combined = [(r["case_name"], float(r["final_err_xy_m"]), "Tuần 5") for r in w5_rows]
    combined += [(r["case_name"], float(r["final_err_xy_m"]), "Tuần 6 (Gazebo)") for r in w6_rows]

    labels = [c[0] for c in combined]
    values = [c[1] for c in combined]
    colors = ["#3b82f6" if c[2] == "Tuần 5" else "#10b981" for c in combined]
    y_pos = np.arange(len(labels))

    ax_bar.barh(y_pos, values, color=colors, height=0.68, edgecolor="white", linewidth=0.6)
    ax_bar.axvline(0.30, color="#dc2626", linestyle="--", linewidth=1.6, label="Ngưỡng nghiệm thu (0.30 m)")

    for y, v in zip(y_pos, values):
        ax_bar.text(v + 0.006, y, f"{v:.3f} m", va="center", ha="left", fontsize=8.3, color="#1f2937")

    w5_patch = patches.Patch(color="#3b82f6", label="Tuần 5 (SITL thuần)")
    w6_patch = patches.Patch(color="#10b981", label="Tuần 6 (Gazebo Sim 8)")
    line_handle = ax_bar.lines[0]
    ax_bar.legend(handles=[w5_patch, w6_patch, line_handle], loc="lower right", framealpha=0.95, fontsize=8.5)

    ax_bar.set_yticks(y_pos)
    ax_bar.set_yticklabels(labels, fontsize=8.6)
    ax_bar.invert_yaxis()
    ax_bar.set_xlim(0.0, 0.355)
    ax_bar.set_xlabel("Sai số ngang cuối e_xy (m)")
    ax_bar.set_title("So sánh sai số hạ cánh e_xy — Tuần 5 & Tuần 6")
    ax_bar.grid(True, axis="x")

    fig.subplots_adjust(wspace=0.42, bottom=0.22)
    out_path = OUT_DIR / "week5_6_accuracy_summary.png"
    fig.savefig(out_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    return out_path


def plot_week6_25m_profile() -> Path | None:
    if not WEEK6_25M_CSV.exists():
        return None
    rows = load_csv_rows(WEEK6_25M_CSV)
    if not rows:
        return None

    handover_re = re.compile(r"Khóa tag hợp lệ:\s*ID=(\d+)\s*\(Alt=(-?[0-9.]+)\s*m")
    fig, (ax_traj, ax_prof) = plt.subplots(
        1, 2, figsize=(13.8, 5.6), gridspec_kw={"width_ratios": [1.0, 1.25]}
    )

    # Left panel: 2D (E, N) convergence from ~9.9 m offset onto (0, 0)
    dist_max_zone = patches.Circle((0, 0), 2.50, fill=False, edgecolor="#d97706", linestyle="--", linewidth=1.2, label="PLND_XY_DIST_MAX = 2.5 m")
    accept_zone = patches.Circle((0, 0), 0.30, facecolor="#86efac", edgecolor="#15803d", alpha=0.5, linewidth=1.2, label="Ngưỡng đạt r = 0.30 m")
    tag1_rect = patches.Rectangle((-2.10, -0.80), 1.60, 1.60, facecolor="#dbeafe", edgecolor="#1d4ed8", linewidth=1.2, alpha=0.75, label="Tag ID=1 (1.60 m)")
    ax_traj.add_patch(tag1_rect)
    ax_traj.add_patch(dist_max_zone)
    ax_traj.add_patch(accept_zone)

    palette = ["#2563eb", "#059669", "#7c3aed", "#d97706"]
    first_prof = None
    max_abs = 8.5

    for idx, r in enumerate(rows):
        case_name = r["case_name"]
        log_path = WEEK6_LOG_DIR / f"{case_name}.log"
        if not log_path.exists():
            continue
        pts = extract_land_segment(parse_track_points(log_path))
        east = [p["east"] for p in pts]
        north = [p["north"] for p in pts]
        max_abs = max(max_abs, max(abs(x) for x in east) + 1.0, max(abs(y) for y in north) + 1.0)
        color = palette[idx % len(palette)]
        err = float(r["final_err_xy_m"])
        short = case_name.replace("week6_25m_", "")
        ax_traj.plot(east, north, color=color, linewidth=2.2, label=f"{short} → {err:.3f} m")
        ax_traj.scatter([east[0]], [north[0]], color=color, s=58, edgecolor="white", linewidth=0.9, zorder=5)

        if first_prof is None:
            land_pts = [p for p in parse_track_points(log_path) if p["mode"] == "LAND"]
            t0 = land_pts[0]["ts"]
            handover_evt = None
            with log_path.open("r", encoding="utf-8") as f:
                for line in f:
                    mh = handover_re.search(line)
                    if mh and int(mh.group(1)) == 0:
                        ts = parse_timestamp(line)
                        if ts is not None:
                            handover_evt = ((ts - t0).total_seconds(), float(mh.group(2)))
                            break
            first_prof = (case_name, t0, land_pts, handover_evt)

    ax_traj.scatter([0.0], [0.0], color="#111827", marker="s", s=70, zorder=7, label="Tag ID=0 (0.40 m, 0,0)")
    ax_traj.scatter([1.2], [1.2], color="#dc2626", marker="X", s=95, zorder=7, label="Nhiễu ID=7 (+1.2, +1.2)")

    ax_traj.set_aspect("equal", adjustable="box")
    ax_traj.set_xlim(-max_abs, max_abs)
    ax_traj.set_ylim(-max_abs, max_abs)
    ax_traj.set_xlabel("Trục Đông — East (m)")
    ax_traj.set_ylabel("Trục Bắc — North (m)")
    ax_traj.set_title("Tuần 6 (25 m) — Quỹ đạo hội tụ 2D & Bàn đáp Đa tỉ lệ")
    ax_traj.grid(True)
    ax_traj.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncol=2, framealpha=0.95, fontsize=8.0)

    # Right panel: Alt(t) & ErrXY(t) for the first 25 m run
    if first_prof is not None:
        case_name, t0, land_pts, handover_evt = first_prof
        t = [(p["ts"] - t0).total_seconds() for p in land_pts]
        alt = [p["alt"] for p in land_pts]
        err_xy = [float(np.hypot(p["north"], p["east"])) for p in land_pts]

        l1 = ax_prof.plot(t, alt, color="#2563eb", linewidth=2.3, label="Độ cao Alt (m)")
        ax_prof.set_xlabel("Thời gian kể từ khi chuyển sang LAND (s)")
        ax_prof.set_ylabel("Độ cao Alt (m)", color="#1d4ed8")
        ax_prof.tick_params(axis="y", labelcolor="#1d4ed8")
        ax_prof.set_ylim(-0.5, max(alt) + 3.0)
        ax_prof.grid(True)

        ax_err = ax_prof.twinx()
        l2 = ax_err.plot(t, err_xy, color="#ea580c", linewidth=2.1, linestyle="--", label="Sai số ngang ErrXY (m)")
        l3 = ax_err.axhline(2.50, color="#d97706", linestyle=":", linewidth=1.3, label="PLND_XY_DIST_MAX (2.5 m)")
        ax_err.set_ylabel("Sai số ngang ErrXY (m)", color="#c2410c")
        ax_err.tick_params(axis="y", labelcolor="#c2410c")
        ax_err.set_ylim(-0.3, max(err_xy) + 1.5)

        if handover_evt is not None:
            ht, ha = handover_evt
            ht_plot = max(0.0, ht)
            ax_prof.scatter([ht_plot], [ha], color="#16a34a", s=70, edgecolor="#111827", zorder=7)
            ax_prof.annotate(
                f"Chuyển giao ID=1 → ID=0\n({ht_plot:.1f} s, Alt={ha:.2f} m)",
                xy=(ht_plot, ha),
                xytext=(min(ht_plot + 2.5, max(t) - 16.0), ha + 6.5),
                fontsize=8.3,
                bbox=dict(boxstyle="round,pad=0.3", fc="#f0fdf4", ec="#16a34a", alpha=0.95),
                arrowprops=dict(arrowstyle="->", color="#16a34a", lw=1.2),
            )

        handles = l1 + l2 + [l3]
        labels = [h.get_label() for h in handles]
        ax_prof.legend(handles, labels, loc="upper right", framealpha=0.95, fontsize=8.4)
        ax_prof.set_title(f"Diễn biến Alt(t) & ErrXY(t) từ 25 m ({case_name.replace('week6_25m_', '')})")

    fig.subplots_adjust(wspace=0.36, bottom=0.22)
    out_path = OUT_DIR / "week6_25m_profile.png"
    fig.savefig(out_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    return out_path


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    outputs = [
        plot_week3_guid_timeout(),
        plot_week5_body_frd_trajectories(),
        plot_week5_plnd_strict_altitude(),
    ]
    try:
        outputs.append(plot_week5_6_accuracy_summary())
    except (ValueError, KeyError, FileNotFoundError) as exc:
        print(f"[WARN] Skipped week5_6_accuracy_summary.png (incomplete local Week 6 suite logs): {exc}")
    p25 = plot_week6_25m_profile()
    if p25 is not None:
        outputs.append(p25)
    print("Generated charts:")
    for p in outputs:
        print(f"  - {p.relative_to(ROOT)} ({p.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()
