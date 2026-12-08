#!/usr/bin/env python3
"""Generate publication-grade figures (COMPAG / 农业工程学报 standards)
for the Master's thesis opening proposal report.

Outputs 600 DPI PNG + vector SVG for 4 figures into:
    docs/opening_proposal/figures/

Run from workspace root (uses system numpy 1.x + matplotlib 3.5.1 via `-s`):
    MPLCONFIGDIR=/tmp/mpl python3 -s docs/opening_proposal/scripts/plot_opening_figures.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.gridspec import GridSpec
from matplotlib.lines import Line2D
import numpy as np


# ---------------------------------------------------------------------------
# Paths (relative to this script — portable across machines)
# ---------------------------------------------------------------------------
SCRIPT_DIR = Path(__file__).resolve().parent
WS_ROOT = SCRIPT_DIR.parents[2]
DATA_JSON = SCRIPT_DIR / "opening_plot_data.json"
KML_PATH = WS_ROOT / "experiments/mission_02/raw/navigation_map.kml"
META_JSON = WS_ROOT / "experiments/mission_02/zones/metadata.json"
OUT_DIR = SCRIPT_DIR.parent / "figures"
OUT_DIR.mkdir(parents=True, exist_ok=True)


# ---------------------------------------------------------------------------
# Top-journal academic styling (COMPAG / 农业工程学报 / Okabe-Ito)
# ---------------------------------------------------------------------------
PALETTE = {
    "blue": "#0072B2",
    "sky": "#56B4E9",
    "vermilion": "#D55E00",
    "green": "#009E73",
    "amber": "#E69F00",
    "purple": "#CC79A7",
    "slate": "#595959",
    "light_gray": "#CBD5E1",
    "dark": "#1E293B",
    "bund": "#B6966C",
    "road": "#E5E7EB",
    "paddy": "#F4F8EF",
}


def setup_academic_style() -> None:
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Noto Sans CJK JP", "WenQuanYi Micro Hei", "DejaVu Sans"],
        "mathtext.fontset": "dejavusans",
        "axes.unicode_minus": False,
        "font.size": 9.5,
        "axes.titlesize": 10.0,
        "axes.labelsize": 10.0,
        "xtick.labelsize": 9.0,
        "ytick.labelsize": 9.0,
        "legend.fontsize": 8.2,
        "axes.linewidth": 0.9,
        "axes.edgecolor": "#222222",
        "axes.labelcolor": "#111111",
        "xtick.color": "#111111",
        "ytick.color": "#111111",
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.major.size": 3.8,
        "ytick.major.size": 3.8,
        "xtick.major.width": 0.8,
        "ytick.major.width": 0.8,
        "grid.color": "#94A3B8",
        "grid.linestyle": "--",
        "grid.linewidth": 0.55,
        "grid.alpha": 0.35,
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "savefig.facecolor": "white",
        "savefig.dpi": 600,
        "svg.fonttype": "path",
    })


def style_open_axes(ax: plt.Axes, grid_axis: str = "y") -> None:
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.yaxis.set_ticks_position("left")
    ax.xaxis.set_ticks_position("bottom")
    if grid_axis:
        ax.grid(True, axis=grid_axis, zorder=0)
        ax.set_axisbelow(True)


def add_panel_label(ax: plt.Axes, label: str, x: float = -0.11, y: float = 1.07) -> None:
    ax.text(
        x, y, label,
        transform=ax.transAxes,
        fontsize=11.5,
        fontweight="bold",
        color="#111111",
        va="top",
        ha="left",
    )


def save_both(fig: plt.Figure, stem: str) -> None:
    png_path = OUT_DIR / f"{stem}.png"
    svg_path = OUT_DIR / f"{stem}.svg"
    fig.savefig(png_path, dpi=600, bbox_inches="tight", pad_inches=0.08)
    fig.savefig(svg_path, bbox_inches="tight", pad_inches=0.08)
    plt.close(fig)
    print(f"Saved: {png_path} ({png_path.stat().st_size/1024:.1f} KB) + {svg_path.name}")


# ---------------------------------------------------------------------------
# KML helper for Figure 1
# ---------------------------------------------------------------------------
KML_NS = {"kml": "http://www.opengis.net/kml/2.2"}
WGS84_A = 6_378_137.0
WGS84_E2 = 0.00669437999014


def load_filtered_kml_points(world_cfg: dict) -> tuple[np.ndarray, np.ndarray]:
    sc = world_cfg["px4_contract"]["spherical_coordinates"]
    base_lon = float(sc["base_lon_deg"])
    base_lat = float(sc["base_lat_deg"])
    angle_deg = float(sc["dominant_row_angle_deg"])
    dx, dy = float(sc["enu_to_field_offset_m"][0]), float(sc["enu_to_field_offset_m"][1])
    bunds = world_cfg["field"]["internal_bunds"]

    lat_rad = math.radians(base_lat)
    sin_lat = math.sin(lat_rad)
    denom = 1.0 - WGS84_E2 * sin_lat * sin_lat
    n_rad = WGS84_A / math.sqrt(denom)
    m_rad = WGS84_A * (1.0 - WGS84_E2) / (denom ** 1.5)
    m_per_deg_lon = math.radians(1.0) * n_rad * math.cos(lat_rad)
    m_per_deg_lat = math.radians(1.0) * m_rad

    th = math.radians(-angle_deg)
    c, s = math.cos(th), math.sin(th)

    root = ET.parse(KML_PATH).getroot()
    kept = []
    filtered = []
    for pm in root.findall(".//kml:Placemark", KML_NS):
        coord = pm.findtext("kml:Point/kml:coordinates", default="", namespaces=KML_NS).strip()
        if not coord:
            continue
        parts = coord.split(",")
        if len(parts) < 2:
            continue
        lon, lat = float(parts[0]), float(parts[1])
        enu_e = (lon - base_lon) * m_per_deg_lon
        enu_n = (lat - base_lat) * m_per_deg_lat
        xf = c * enu_e - s * enu_n + dx
        yf = s * enu_e + c * enu_n + dy
        if any(b["filter_xf_range_m"][0] <= xf <= b["filter_xf_range_m"][1] for b in bunds):
            filtered.append((xf, yf))
        elif -1.0 <= xf <= 100.0 and -1.0 <= yf <= 50.5:
            kept.append((xf, yf))
    return np.array(kept, dtype=float), np.array(filtered, dtype=float)


# ---------------------------------------------------------------------------
# Figure 1: Full 99 m x 49.5 m Paddy Field & Five Experimental Zones (Z1-Z5)
# ---------------------------------------------------------------------------
def make_fig1(data: dict, meta: dict) -> None:
    world_cfg = data["field"]["world_cfg"]
    kept_pts, _ = load_filtered_kml_points(world_cfg)
    bunds = world_cfg["field"]["internal_bunds"]
    L = float(world_cfg["field"]["length_along_row_m"])  # 99.0
    W = float(world_cfg["field"]["width_across_row_m"])  # 49.5
    rw = float(world_cfg["field"]["concrete_road"]["width_m"])  # 4.5

    fig, ax = plt.subplots(figsize=(11.2, 5.75))

    # 1. Outer concrete farm roads (all 4 sides)
    ax.add_patch(patches.Rectangle(
        (-rw, -rw), L + 2 * rw, W + 2 * rw,
        facecolor=PALETTE["road"], edgecolor="#9CA3AF", linewidth=0.9, zorder=1
    ))

    # 2. Paddy field interior base
    ax.add_patch(patches.Rectangle(
        (0.0, 0.0), L, W,
        facecolor=PALETTE["paddy"], edgecolor="#4B5563", linewidth=1.3, zorder=2
    ))

    # 3. Filtered real missing-seedling scatter points
    ax.scatter(
        kept_pts[:, 0], kept_pts[:, 1],
        s=1.4, c="#5E8C6A", alpha=0.45, linewidths=0, rasterized=True, zorder=3
    )

    # 4. Three internal raised paddy bunds
    for idx, b in enumerate(bunds, start=1):
        cx = float(b["center_xf_m"])
        bw = float(b["width_m"])
        ax.add_patch(patches.Rectangle(
            (cx - bw / 2.0, 0.0), bw, W,
            facecolor=PALETTE["bund"], edgecolor="#7C5E3B",
            linewidth=0.8, hatch="///", alpha=0.88, zorder=4
        ))
        ax.text(
            cx, W + 0.85, f"田埂{idx}\n({cx:.1f} m)",
            ha="center", va="bottom", fontsize=7.8, color="#6B4F2C", fontweight="bold", zorder=10
        )

    # Bay labels cleanly placed in open areas of each bay
    bay_labels = [
        (12.0, 24.5, "格田 1"),
        (36.9, 25.5, "格田 2"),
        (61.7, 4.8, "格田 3（未选区）"),
        (87.0, 10.5, "格田 4"),
    ]
    for bx, by, blab in bay_labels:
        ax.text(
            bx, by, blab, ha="center", va="center",
            fontsize=8.5, color="#64748B", fontweight="bold", alpha=0.85,
            bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="none", alpha=0.72),
            zorder=5
        )

    # 5. Five experimental zones (Z1-Z5) + concrete road depots + entry arrows
    zone_colors = {
        "Z1": PALETTE["blue"],
        "Z2": PALETTE["vermilion"],
        "Z3": PALETTE["green"],
        "Z4": PALETTE["purple"],
        "Z5": "#C97A00",
    }
    zone_short = {
        "Z1": ("Z1 低密首飞区", "208点 | 0.74点/m²\n最大弯度 29.7 cm"),
        "Z2": ("Z2 极高密压测区", "1372点 | 4.57点/m²\n最大弯度 31.6 cm"),
        "Z3": ("Z3 极稀疏转场区", "151点 | 0.47点/m²\n最大弯度 13.6 cm"),
        "Z4": ("Z4 中密斑块区", "438点 | 1.46点/m²\n最大弯度 11.9 cm"),
        "Z5": ("Z5 密度梯度区", "878点 | 2.74点/m²\n最大弯度 21.9 cm"),
    }
    label_pos = {
        "Z1": (11.0, 8.0),
        "Z2": (12.0, 40.5),
        "Z3": (38.0, 11.0),
        "Z4": (38.0, 40.5),
        "Z5": (87.0, 30.0),
    }
    entry_target = {
        "Z1": (1.0, 8.0),
        "Z2": (2.0, 37.5),
        "Z3": (38.0, 3.0),
        "Z4": (28.0, 47.0),
        "Z5": (97.0, 30.0),
    }
    depot_label_pos = {
        "Z1": (-2.8, 5.2, "center", "top", "D-Z1"),
        "Z2": (-2.8, 34.8, "center", "top", "D-Z2"),
        "Z3": (34.8, -2.5, "right", "center", "D-Z3"),
        "Z4": (-3.5, 50.8, "left", "bottom", "D-Z4 (跨埂 30.5 m)"),
        "Z5": (101.8, 27.1, "center", "top", "D-Z5"),
    }

    for z in meta["zones"]:
        zid = z["id"]
        col = zone_colors[zid]
        x0, x1 = z["field_xf_m"]
        y0, y1 = z["field_yf_m"]
        dx_d, dy_d = z["sim_depot_field_xy_m"]

        mask = (
            (kept_pts[:, 0] >= x0) & (kept_pts[:, 0] <= x1) &
            (kept_pts[:, 1] >= y0) & (kept_pts[:, 1] <= y1)
        )
        ax.scatter(
            kept_pts[mask, 0], kept_pts[mask, 1],
            s=2.4, c=col, alpha=0.55, linewidths=0, rasterized=True, zorder=5
        )
        ax.add_patch(patches.Rectangle(
            (x0, y0), x1 - x0, y1 - y0,
            facecolor=col, alpha=0.11, edgecolor="none", zorder=5
        ))
        ax.add_patch(patches.Rectangle(
            (x0, y0), x1 - x0, y1 - y0,
            facecolor="none", edgecolor=col, linewidth=2.0, zorder=6
        ))

        lx, ly = label_pos[zid]
        title_txt, detail_txt = zone_short[zid]
        ax.text(
            lx, ly, f"{title_txt}\n{detail_txt}",
            ha="center", va="center", fontsize=8.0, color="#111111",
            linespacing=1.28,
            bbox=dict(
                boxstyle="round,pad=0.32",
                facecolor="white", edgecolor=col, linewidth=1.15, alpha=0.92,
            ),
            zorder=9,
        )

        ax.plot(
            dx_d, dy_d, marker="*", markersize=11.5,
            color=col, markeredgecolor="white", markeredgewidth=0.9, zorder=11
        )
        tx, ty = entry_target[zid]
        ax.annotate(
            "", xy=(tx, ty), xytext=(dx_d, dy_d),
            arrowprops=dict(
                arrowstyle="-|>,head_length=0.55,head_width=0.32",
                color=col, lw=1.45, ls="--", shrinkA=5, shrinkB=2
            ),
            zorder=10,
        )
        dlx, dly, ha_d, va_d, dtxt = depot_label_pos[zid]
        ax.text(
            dlx, dly, dtxt, ha=ha_d, va=va_d,
            fontsize=7.6, fontweight="bold", color=col,
            bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.86),
            zorder=11,
        )

    # Road annotation cleanly centered under Bay 3-4 (zero overlap with D-Z3)
    ax.text(
        72.0, -2.35, "外围水泥机耕道（宽 4.5 m，实机安全起降补给区）",
        ha="center", va="center", fontsize=8.2, color="#374151", fontweight="bold", zorder=8
    )

    # Clean legend inside empty Bay 3 center
    legend_handles = [
        Line2D([0], [0], marker="o", color="w", label="实测缺苗点 (KML 滤埂后)",
               markerfacecolor="#5E8C6A", markersize=5.0, alpha=0.75),
        patches.Patch(facecolor=PALETTE["bund"], edgecolor="#7C5E3B", hatch="///",
                      label="田内田埂 (禁降区, 宽 0.9~1.0 m)"),
        patches.Patch(facecolor=PALETTE["road"], edgecolor="#9CA3AF",
                      label="外围水泥机耕道 (宽 4.5 m)"),
        Line2D([0], [0], marker="*", color="w", label="场外预设起降点 (D-Z1~Z5)",
               markerfacecolor="#334155", markeredgecolor="white", markersize=11),
        Line2D([0], [0], color="#334155", lw=1.4, ls="--", label="入区转场方向"),
    ]
    leg = ax.legend(
        handles=legend_handles,
        loc="center",
        bbox_to_anchor=(0.625, 0.36),
        frameon=True,
        facecolor="white",
        edgecolor="#CBD5E1",
        framealpha=0.95,
        fontsize=7.9,
        handlelength=1.8,
        borderpad=0.58,
        labelspacing=0.45,
    )
    leg.set_zorder(12)

    # Scale bar + North arrow cleanly in upper half of empty Bay 3
    sb_x0, sb_y0 = 56.7, 34.5
    ax.plot([sb_x0, sb_x0 + 10.0], [sb_y0, sb_y0], color="#111111", lw=2.3, zorder=12)
    ax.plot([sb_x0, sb_x0], [sb_y0 - 0.6, sb_y0 + 0.6], color="#111111", lw=1.4, zorder=12)
    ax.plot([sb_x0 + 10.0, sb_x0 + 10.0], [sb_y0 - 0.6, sb_y0 + 0.6], color="#111111", lw=1.4, zorder=12)
    ax.text(sb_x0 + 5.0, sb_y0 + 1.0, "10 m", ha="center", va="bottom",
            fontsize=8.2, fontweight="bold", color="#111111", zorder=12)

    nx, ny = 61.7, 39.2
    ax.annotate(
        "", xy=(nx, ny + 4.8), xytext=(nx, ny),
        arrowprops=dict(arrowstyle="-|>,head_length=0.65,head_width=0.4", color="#111111", lw=1.6),
        zorder=12
    )
    ax.text(nx, ny + 5.3, "N (主行向 -2.1°)", ha="center", va="bottom",
            fontsize=8.0, fontweight="bold", color="#111111",
            bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.80),
            zorder=12)

    ax.set_xlim(-6.2, 106.2)
    ax.set_ylim(-5.6, 55.4)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("沿垄方向 x / m")
    ax.set_ylabel("跨垄方向 y / m")
    ax.set_xticks(np.arange(0, 101, 10))
    ax.set_yticks(np.arange(0, 51, 10))
    ax.tick_params(top=True, right=True, direction="in")

    save_both(fig, "fig1_field_five_zones")


# ---------------------------------------------------------------------------
# Figure 2: Z2 4-Stage Closed-Loop Ablation + Global 5-Zone Benefit (2x2)
# ---------------------------------------------------------------------------
def make_fig2(data: dict) -> None:
    z2 = data["ablation_z2"]
    g5 = data["global_5zone_planner"]
    labels = ["基线\n(run01)", "阶段一\n(opt1)", "阶段二初版\n(opt2)", "阶段二终版\n(opt2b)"]
    x = np.arange(len(labels))

    fig, axes = plt.subplots(2, 2, figsize=(11.5, 7.8))
    plt.subplots_adjust(wspace=0.30, hspace=0.34)

    # ---- (a) Z2 Sortie-1 Time Decomposition & Stop Count ----
    ax = axes[0, 0]
    style_open_axes(ax, "y")
    work = np.array([r["work_s"] for r in z2])
    transit = np.array([r["transit_s"] for r in z2])
    settle = np.array([r["settle_s"] for r in z2])
    tot = np.array([r["tot_s"] for r in z2])
    other = np.maximum(0.0, tot - (work + transit + settle))
    stops = [r["settle_count"] for r in z2]
    timeouts = [r["settle_timeouts"] for r in z2]

    w = 0.50
    ax.bar(x, work, w, label="作业 (WORK)", color=PALETTE["blue"], edgecolor="white", lw=0.6, zorder=3)
    ax.bar(x, transit, w, bottom=work, label="转场 (TRANSIT)", color=PALETTE["amber"], edgecolor="white", lw=0.6, zorder=3)
    ax.bar(x, settle, w, bottom=work + transit, label="稳态停顿 (SETTLE)", color=PALETTE["green"], edgecolor="white", lw=0.6, zorder=3)
    ax.bar(x, other, w, bottom=work + transit + settle, label="起降 (TO/LAND)", color="#CBD5E1", edgecolor="white", lw=0.6, zorder=3)

    ax.axhline(460.0, color=PALETTE["vermilion"], lw=1.4, ls="--", zorder=4)
    ax.text(3.46, 467.0, "续航上限 460 s", color=PALETTE["vermilion"],
            fontsize=8.2, fontweight="bold", ha="right", va="bottom")

    for i in range(4):
        tag = f"{tot[i]:.1f} s\n({stops[i]}停" + (f", {timeouts[i]}超时)" if timeouts[i] else ")")
        col_txt = PALETTE["vermilion"] if i in (0, 2) else "#111111"
        y_off = 12.0 if i == 0 else 8.0
        ax.text(x[i], tot[i] + y_off, tag, ha="center", va="bottom",
                fontsize=7.9, fontweight="bold" if i in (0, 3) else "normal", color=col_txt)

    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("单架次时长 / s")
    ax.set_ylim(0, 615)
    ax.legend(loc="upper right", bbox_to_anchor=(1.0, 1.0), ncol=2, frameon=False,
              fontsize=7.7, columnspacing=0.95)
    add_panel_label(ax, "(a)")

    # ---- (b) Z2 FIRE Trigger Tilt Distribution ----
    ax = axes[0, 1]
    style_open_axes(ax, "y")
    tilts_list = [np.array(r["fire_tilts"], dtype=float) for r in z2]
    stage_cols = [PALETTE["slate"], PALETTE["amber"], PALETTE["vermilion"], PALETTE["green"]]

    ax.axhspan(0.0, 0.5, color=PALETTE["green"], alpha=0.09, zorder=1)
    ax.axhline(0.5, color=PALETTE["green"], lw=1.0, ls=":", zorder=2)
    ax.text(3.45, 0.55, "近水平区 ≤0.5°", color="#047857", fontsize=7.8, ha="right", va="bottom")

    rng = np.random.default_rng(42)
    for i, arr in enumerate(tilts_list):
        jitter = rng.uniform(-0.18, 0.18, size=len(arr))
        ax.scatter(
            np.full_like(arr, x[i]) + jitter, arr,
            s=11, color=stage_cols[i], alpha=0.35, linewidths=0, zorder=3
        )

    bp = ax.boxplot(
        tilts_list, positions=x, widths=0.38, patch_artist=True,
        showfliers=False,
        medianprops=dict(color="#111111", lw=1.8),
        whiskerprops=dict(color="#334155", lw=1.1),
        capprops=dict(color="#334155", lw=1.1),
        zorder=4,
    )
    for patch, col in zip(bp["boxes"], stage_cols):
        patch.set_facecolor(col)
        patch.set_alpha(0.32)
        patch.set_edgecolor(col)
        patch.set_linewidth(1.3)

    for i, arr in enumerate(tilts_list):
        med = float(np.median(arr))
        p05 = float(np.mean(arr <= 0.5) * 100.0)
        mx = float(np.max(arr))
        ax.text(
            x[i], mx + 0.14,
            f"中位 {med:.2f}°\n≤0.5°: {p05:.1f}%",
            ha="center", va="bottom", fontsize=7.8,
            fontweight="bold" if i == 3 else "normal",
            color=PALETTE["vermilion"] if i == 2 else ("#047857" if i == 3 else "#111111"),
        )

    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("抛投瞬时倾角 / (°)")
    ax.set_ylim(-0.05, 4.35)
    add_panel_label(ax, "(b)")

    # ---- (c) Dynamic Load: Peak Accel + Per-Target Energy Proxy ----
    ax = axes[1, 0]
    style_open_axes(ax, "y")
    acc_max = np.array([r["acc_max"] for r in z2])
    eng_pt = np.array([r["energy_per_pt"] for r in z2])
    bar_cols = [PALETTE["sky"], PALETTE["amber"], PALETTE["vermilion"], PALETTE["blue"]]

    ax.bar(x - 0.16, acc_max, width=0.34, color=bar_cols, edgecolor="#1E293B", lw=0.7,
           label="水平加速度峰值", zorder=3)
    ax.axhline(1.0, color="#475569", lw=1.1, ls="--", zorder=2)
    ax.text(3.48, 1.04, r"平顺参考 1.00 $\mathrm{m\cdot s^{-2}}$",
            fontsize=7.6, color="#475569", ha="right", va="bottom")

    for i, val in enumerate(acc_max):
        if i == 3:
            ax.text(x[i] - 0.16, val - 0.10, f"{val:.2f}", ha="center", va="top",
                    fontsize=8.1, fontweight="bold", color="white", zorder=6)
        else:
            ax.text(x[i] - 0.16, val + 0.035, f"{val:.2f}", ha="center", va="bottom",
                    fontsize=8.0, fontweight="bold" if i == 2 else "normal",
                    color=PALETTE["vermilion"] if i == 2 else "#111111", zorder=6)

    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.spines["left"].set_visible(False)
    ax2.spines["right"].set_color("#8E2468")
    ax2.tick_params(axis="y", colors="#7E2261", direction="in")
    ax2.plot(
        x + 0.16, eng_pt, color="#8E2468", marker="D", markersize=6.2,
        lw=1.8, markerfacecolor="white", markeredgewidth=1.6,
        label=r"单点激励积分 $\int a^2\mathrm{d}t/N$", zorder=5
    )
    eng_offsets = [-0.055, -0.055, +0.050, -0.058]
    for i, val in enumerate(eng_pt):
        dy_e = eng_offsets[i]
        ax2.text(x[i] + 0.16, val + dy_e, f"{val:.2f}", ha="center",
                 va="bottom" if dy_e > 0 else "top",
                 fontsize=8.0, fontweight="bold", color="#8E2468",
                 bbox=dict(boxstyle="round,pad=0.08", fc="white", ec="none", alpha=0.78),
                 zorder=6)

    # Clean top-right annotation for opt2 mismatch peak (clear of right spine)
    ax.annotate(
        "带宽失配峰值\n(opt2b 降 35.3%)",
        xy=(2 - 0.14, 1.51), xytext=(2.68, 1.76),
        fontsize=7.7, color=PALETTE["vermilion"], fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.22", fc="#FFF7ED", ec=PALETTE["vermilion"], lw=0.8),
        arrowprops=dict(arrowstyle="-|>", color=PALETTE["vermilion"], lw=1.15),
        ha="center", va="center", zorder=7,
    )

    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel(r"水平加速度峰值 / ($\mathrm{m\cdot s^{-2}}$)")
    ax2.set_ylabel(r"单点激励积分 / ($\mathrm{m^{2}\cdot s^{-3}}$)", color="#7E2261")
    ax.set_ylim(0, 1.98)
    ax2.set_ylim(0, 1.18)

    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", frameon=False, fontsize=7.8)
    add_panel_label(ax, "(c)")

    # ---- (d) Global 5-Zone Planning Benefit (2,899 Targets) ----
    ax = axes[1, 1]
    style_open_axes(ax, "y")
    sorties = np.array(g5["sorties"], dtype=float)
    tot_min = np.array(g5["total_time_min"], dtype=float)
    viols = g5["violations"]
    s_cols = [PALETTE["slate"], PALETTE["amber"], PALETTE["sky"], PALETTE["green"]]

    ax.bar(x - 0.16, sorties, width=0.34, color=s_cols, edgecolor="#1E293B", lw=0.7,
           label="五区总架次 K", zorder=3)
    for i, s_val in enumerate(sorties):
        v_txt = f"{int(s_val)}次\n(12超限)" if viols[i] > 0 else f"{int(s_val)}次"
        ax.text(x[i] - 0.16, s_val + 0.65, v_txt, ha="center", va="bottom",
                fontsize=7.9, fontweight="bold" if i in (0, 3) else "normal",
                color=PALETTE["vermilion"] if viols[i] > 0 else "#111111")

    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.spines["left"].set_visible(False)
    ax2.spines["right"].set_color(PALETTE["blue"])
    ax2.tick_params(axis="y", colors=PALETTE["blue"], direction="in")
    ax2.plot(
        x + 0.16, tot_min, color=PALETTE["blue"], marker="o", markersize=6.2,
        lw=1.8, markerfacecolor="white", markeredgewidth=1.6,
        label="五区总飞行时长", zorder=5
    )
    tm_offsets = [-12.0, -12.0, -13.0, -13.0]
    for i, tm in enumerate(tot_min):
        ax2.text(x[i] + 0.16, tm + tm_offsets[i], f"{tm:.1f}", ha="center", va="top",
                 fontsize=8.0, fontweight="bold", color=PALETTE["blue"],
                 bbox=dict(boxstyle="round,pad=0.08", fc="white", ec="none", alpha=0.80),
                 zorder=6)

    ax.text(
        0.97, 0.96,
        "终版 (opt2b) 相对基线:\n架次 -18.8% | 时长 -20.3%\n起停 -47.2% | 0 超限",
        transform=ax.transAxes, ha="right", va="top", fontsize=7.8, color="#065F46",
        bbox=dict(boxstyle="round,pad=0.30", fc="#ECFDF5", ec=PALETTE["green"], lw=0.9),
    )

    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("五区总架次 K / 次")
    ax2.set_ylabel("五区总飞行时长 / min", color=PALETTE["blue"])
    ax.set_ylim(0, 42.5)
    ax2.set_ylim(90, 265)

    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    leg_d = ax.legend(
        h1 + h2, l1 + l2, loc="lower left",
        frameon=True, facecolor="white", framealpha=0.93, edgecolor="#CBD5E1",
        fontsize=7.8, borderpad=0.4
    )
    leg_d.set_zorder(10)
    add_panel_label(ax, "(d)")

    save_both(fig, "fig2_z2_4stage_ablation")


# ---------------------------------------------------------------------------
# Figure 3: Curved-Row Lateral-Accel Limiting Mechanism (Z2_R18_P0426)
# ---------------------------------------------------------------------------
def make_fig3(data: dict) -> None:
    c2 = data["r18_curve_opt2"]
    c2b = data["r18_curve_opt2b"]

    t2 = np.array(c2["t"], dtype=float)
    ref2 = np.array(c2["ref"], dtype=float)
    gt2 = np.array(c2["gt"], dtype=float)
    v2 = np.array(c2["v"], dtype=float)

    t2b = np.array(c2b["t"], dtype=float)
    ref2b = np.array(c2b["ref"], dtype=float)
    gt2b = np.array(c2b["gt"], dtype=float)
    v2b = np.array(c2b["v"], dtype=float)

    targets = c2b["targets"]
    p426 = [tg for tg in targets if tg["id"] == "Z2_R18_P0426"][0]
    p426_e, p426_n = float(p426["e"]), float(p426["n"])

    i2_gt = int(np.argmin(np.abs(gt2[:, 0] - p426_e)))
    i2b_gt = int(np.argmin(np.abs(gt2b[:, 0] - p426_e)))
    t2_pass = t2[i2_gt]
    t2b_pass = t2b[i2b_gt]

    dn2_gt = (gt2[:, 1] - np.interp(gt2[:, 0], ref2[:, 0], ref2[:, 1])) * 100.0
    dn2b_gt = (gt2b[:, 1] - np.interp(gt2b[:, 0], ref2b[:, 0], ref2b[:, 1])) * 100.0

    fig = plt.figure(figsize=(11.5, 5.25))
    gs = GridSpec(2, 2, figure=fig, width_ratios=[1.24, 1.0], wspace=0.27, hspace=0.34)

    # ---- (a) Planar Trajectory (E, N) ----
    ax_a = fig.add_subplot(gs[:, 0])
    ax_a.grid(True, linestyle="--", alpha=0.30, zorder=0)
    ax_a.set_axisbelow(True)

    tol_circle = patches.Ellipse(
        (p426_e, p426_n), width=0.08, height=0.08,
        facecolor=PALETTE["green"], alpha=0.18,
        edgecolor=PALETTE["green"], lw=1.3, ls="--", zorder=2,
        label="P0426 容差圈 (±4 cm)"
    )
    ax_a.add_patch(tol_circle)

    ax_a.plot(ref2b[:, 0], ref2b[:, 1], color="#111111", lw=1.6, ls="--",
              label=r"$C^2$ 样条参考轨迹", zorder=3)
    ax_a.plot(gt2[:, 0], gt2[:, 1], color=PALETTE["vermilion"], lw=2.0,
              label="opt2 实测 (无曲率限速)", zorder=4)
    ax_a.plot(gt2b[:, 0], gt2b[:, 1], color=PALETTE["blue"], lw=2.1,
              label=r"opt2b 实测 ($a_{\mathrm{lat}}\leq 0.025\ \mathrm{m\cdot s^{-2}}$)", zorder=5)

    for idx_tg, tg in enumerate(targets):
        te, tn = float(tg["e"]), float(tg["n"])
        is_426 = tg["id"] == "Z2_R18_P0426"
        ax_a.scatter(
            [te], [tn],
            s=76 if is_426 else 42,
            marker="*" if is_426 else "o",
            color="#B91C1C" if is_426 else "#1E293B",
            edgecolors="white", linewidths=0.8, zorder=7,
        )
        short_id = tg["id"].split("_")[-1]
        dy_lab = 0.017 if idx_tg != 1 else -0.020
        if is_426:
            dy_lab = 0.044
        ax_a.text(
            te, tn + dy_lab, short_id,
            ha="center", va="bottom" if dy_lab > 0 else "top",
            fontsize=8.0, fontweight="bold" if is_426 else "normal",
            color="#991B1B" if is_426 else "#334155", zorder=8,
        )

    ax_a.scatter([gt2[i2_gt, 0]], [gt2[i2_gt, 1]], s=54, marker="X",
                 color=PALETTE["vermilion"], edgecolors="white", lw=0.7, zorder=8)
    ax_a.scatter([gt2b[i2b_gt, 0]], [gt2b[i2b_gt, 1]], s=46, marker="s",
                 color=PALETTE["blue"], edgecolors="white", lw=0.7, zorder=8)

    # Bottom-left callout for opt2 miss (clear of bottom-right legend)
    ax_a.annotate(
        f"opt2 弯道南偏 {(gt2[i2_gt,1]-p426_n)*100:.1f} cm\n越出 4 cm 圈 → 漏抛 (MISSED)",
        xy=(gt2[i2_gt, 0] - 0.015, gt2[i2_gt, 1]),
        xytext=(5.40, 3.742),
        fontsize=8.0, fontweight="bold", color=PALETTE["vermilion"],
        bbox=dict(boxstyle="round,pad=0.28", fc="#FFF7ED", ec=PALETTE["vermilion"], lw=0.9),
        arrowprops=dict(arrowstyle="-|>", color=PALETTE["vermilion"], lw=1.25, connectionstyle="arc3,rad=0.14"),
        zorder=9,
    )
    # Top-left callout for opt2b hit
    ax_a.annotate(
        f"opt2b 跨行偏差 {(gt2b[i2b_gt,1]-p426_n)*100:+.1f} cm\n倾角 0.14° → 精准命中 (FIRE)",
        xy=(gt2b[i2b_gt, 0], gt2b[i2b_gt, 1]),
        xytext=(5.44, 3.932),
        fontsize=8.0, fontweight="bold", color=PALETTE["blue"],
        bbox=dict(boxstyle="round,pad=0.28", fc="#EFF6FF", ec=PALETTE["blue"], lw=0.9),
        arrowprops=dict(arrowstyle="-|>", color=PALETTE["blue"], lw=1.25, connectionstyle="arc3,rad=-0.12"),
        zorder=9,
    )

    ax_a.set_xlim(5.35, 7.35)
    ax_a.set_ylim(3.715, 3.978)
    ax_a.set_xlabel("东向局部坐标 E / m")
    ax_a.set_ylabel("北向局部坐标 N / m（纵向放大显示横向偏差）")
    ax_a.tick_params(top=True, right=True, direction="in")
    ax_a.legend(loc="lower right", frameon=True, facecolor="white", edgecolor="#CBD5E1",
                framealpha=0.95, fontsize=7.6, borderpad=0.45)
    add_panel_label(ax_a, "(a)", x=-0.12, y=1.05)

    # ---- (b) Along-Row Speed Profile v(t) ----
    ax_b = fig.add_subplot(gs[0, 1])
    style_open_axes(ax_b, "y")
    ax_b.plot(t2, v2, color=PALETTE["vermilion"], lw=1.9, label="opt2 (无曲率限速)", zorder=4)
    ax_b.plot(t2b, v2b, color=PALETTE["blue"], lw=2.0, label="opt2b (曲率限速 + 带宽匹配)", zorder=5)
    ax_b.axhline(0.30, color="#64748B", lw=1.0, ls=":", zorder=2)
    ax_b.text(13.6, 0.308, r"标称作业速 0.30 $\mathrm{m\cdot s^{-1}}$",
              fontsize=7.6, color="#475569", ha="right", va="bottom")

    ax_b.axvline(t2_pass, color=PALETTE["vermilion"], lw=1.0, ls="--", alpha=0.65)
    ax_b.axvline(t2b_pass, color=PALETTE["blue"], lw=1.0, ls="--", alpha=0.65)
    ax_b.annotate(
        rf"起步超调 {v2.max():.2f} $\mathrm{{m\cdot s^{{-1}}}}$",
        xy=(t2[int(np.argmax(v2))], v2.max()), xytext=(2.55, 0.452),
        fontsize=7.8, fontweight="bold", color=PALETTE["vermilion"],
        arrowprops=dict(arrowstyle="-|>", color=PALETTE["vermilion"], lw=1.05),
        va="center",
    )
    ax_b.annotate(
        rf"弯道限速稳行 ≈{v2b.max():.2f} $\mathrm{{m\cdot s^{{-1}}}}$",
        xy=(6.0, 0.188), xytext=(6.6, 0.055),
        fontsize=7.8, fontweight="bold", color=PALETTE["blue"],
        arrowprops=dict(arrowstyle="-|>", color=PALETTE["blue"], lw=1.05),
        va="center",
    )

    ax_b.set_xlim(0, 13.8)
    ax_b.set_ylim(0.0, 0.51)
    ax_b.set_ylabel(r"水平速度 v / ($\mathrm{m\cdot s^{-1}}$)")
    ax_b.legend(loc="upper right", frameon=False, fontsize=7.6)
    add_panel_label(ax_b, "(b)", x=-0.14, y=1.12)

    # ---- (c) Cross-Track Tracking Error dN(t) ----
    ax_c = fig.add_subplot(gs[1, 1], sharex=ax_b)
    style_open_axes(ax_c, "y")

    ax_c.axhspan(-4.0, 4.0, color=PALETTE["green"], alpha=0.11, zorder=1)
    ax_c.axhline(4.0, color=PALETTE["green"], lw=0.95, ls="--", zorder=2)
    ax_c.axhline(-4.0, color=PALETTE["green"], lw=0.95, ls="--", zorder=2)
    ax_c.axhline(0.0, color="#64748B", lw=0.7, ls=":", zorder=2)
    ax_c.text(13.6, 2.0, "±4 cm 命中容差带", fontsize=7.6, color="#047857", ha="right", va="center")

    ax_c.plot(t2, dn2_gt, color=PALETTE["vermilion"], lw=1.9, label="opt2 GT 跨行偏差", zorder=4)
    ax_c.plot(t2b, dn2b_gt, color=PALETTE["blue"], lw=2.0, label="opt2b GT 跨行偏差", zorder=5)

    ax_c.scatter([t2_pass], [dn2_gt[i2_gt]], s=48, marker="X",
                 color=PALETTE["vermilion"], edgecolors="white", lw=0.6, zorder=6)
    ax_c.scatter([t2b_pass], [dn2b_gt[i2b_gt]], s=42, marker="s",
                 color=PALETTE["blue"], edgecolors="white", lw=0.6, zorder=6)
    ax_c.axvline(t2_pass, color=PALETTE["vermilion"], lw=1.0, ls="--", alpha=0.65)
    ax_c.axvline(t2b_pass, color=PALETTE["blue"], lw=1.0, ls="--", alpha=0.65)

    ax_c.annotate(
        f"过 P0426: {dn2_gt[i2_gt]:.1f} cm\n(越界漏抛)",
        xy=(t2_pass, dn2_gt[i2_gt]), xytext=(3.75, -9.8),
        fontsize=7.7, fontweight="bold", color=PALETTE["vermilion"],
        bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.86),
        arrowprops=dict(arrowstyle="-|>", color=PALETTE["vermilion"], lw=1.05),
        va="center",
    )
    ax_c.annotate(
        f"过 P0426: {dn2b_gt[i2b_gt]:+.1f} cm",
        xy=(t2b_pass, dn2b_gt[i2b_gt]), xytext=(7.8, 5.5),
        fontsize=7.8, fontweight="bold", color=PALETTE["blue"],
        arrowprops=dict(arrowstyle="-|>", color=PALETTE["blue"], lw=1.05),
        va="center",
    )

    ax_c.set_ylim(-12.2, 7.6)
    ax_c.set_xlabel("弯道行作业时刻 t / s")
    ax_c.set_ylabel("跨行误差 dN / cm")
    ax_c.legend(loc="lower right", frameon=True, facecolor="white",
                framealpha=0.92, edgecolor="none", fontsize=7.5)
    add_panel_label(ax_c, "(c)", x=-0.14, y=1.12)

    save_both(fig, "fig3_r18_curvature_mechanism")


# ---------------------------------------------------------------------------
# Figure 4: Full 5-Zone (Z1-Z5) gz_5620 + opt2b Generalization Validation (1x3)
# ---------------------------------------------------------------------------
def make_fig4(data: dict) -> None:
    z5 = data["five_zones_opt2b"]
    g5 = data["global_5zone_planner"]
    zlabels = ["Z1\n低密", "Z2\n极高密", "Z3\n极稀疏", "Z4\n中密", "Z5\n梯度"]
    x = np.arange(5)

    fig, axes = plt.subplots(1, 3, figsize=(12.4, 4.55))
    plt.subplots_adjust(wspace=0.30)

    # ---- (a) C++ Planned vs Gazebo Actual W+T & Total Flight Time ----
    ax = axes[0]
    style_open_axes(ax, "y")
    pred_wt = np.array([r["pred_wt_s"] for r in z5])
    real_wt = np.array([r["real_wt_s"] for r in z5])
    tot_s = np.array([r["tot_s"] for r in z5])
    err_pct = np.abs(real_wt - pred_wt) / real_wt * 100.0

    w = 0.34
    ax.bar(x - w / 2, pred_wt, w, color=PALETTE["sky"], edgecolor="#1E293B", lw=0.6,
           label="C++ 规划 W+T", zorder=3)
    ax.bar(x + w / 2, real_wt, w, color=PALETTE["blue"], edgecolor="#1E293B", lw=0.6,
           label="Gazebo 实测 W+T", zorder=3)
    ax.plot(x, tot_s, color=PALETTE["vermilion"], marker="D", markersize=5.8,
            lw=1.4, ls="-.", markerfacecolor="white", markeredgewidth=1.4,
            label="总飞行时长 (含起降停顿)", zorder=5)

    ax.axhline(460.0, color=PALETTE["vermilion"], lw=1.3, ls="--", zorder=4)
    ax.text(4.48, 468.0, "续航上限 460 s", color=PALETTE["vermilion"],
            fontsize=7.8, fontweight="bold", ha="right", va="bottom")

    for i in range(5):
        ax.text(x[i], real_wt[i] - 32.0, f"Δ{err_pct[i]:.2f}%", ha="center", va="center",
                fontsize=7.2, color="white", fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.14", fc="#0B4F78", ec="none", alpha=0.86),
                zorder=6)
        # Put Z3 total time cleanly below its diamond so it never touches the 460 s red line
        if i == 2:
            ax.text(x[i], tot_s[i] - 14.0, f"{tot_s[i]:.0f} s", ha="center", va="top",
                    fontsize=7.7, fontweight="bold", color=PALETTE["vermilion"],
                    bbox=dict(boxstyle="round,pad=0.10", fc="white", ec="none", alpha=0.85),
                    zorder=6)
        else:
            ax.text(x[i], tot_s[i] + 10.0, f"{tot_s[i]:.0f} s", ha="center", va="bottom",
                    fontsize=7.7, fontweight="bold", color=PALETTE["vermilion"], zorder=6)

    ax.text(
        0.04, 0.97, "预测均值误差: 0.25%\n五区均满足 < 460 s",
        transform=ax.transAxes, ha="left", va="top", fontsize=7.6, color="#0B4F78",
        bbox=dict(boxstyle="round,pad=0.25", fc="#F0F9FF", ec=PALETTE["blue"], lw=0.8),
    )

    ax.set_xticks(x)
    ax.set_xticklabels(zlabels)
    ax.set_ylabel("时间 / s")
    ax.set_ylim(0, 555)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 0.015), frameon=True,
              facecolor="white", framealpha=0.93, edgecolor="#E2E8F0", fontsize=7.3)
    add_panel_label(ax, "(a)", x=-0.15, y=1.08)

    # ---- (b) Per-Zone FIRE Trigger Tilt Distributions (392 drops) ----
    ax = axes[1]
    style_open_axes(ax, "y")
    tilts = [np.array(r["fire_tilts"], dtype=float) for r in z5]
    z_cols = [PALETTE["blue"], PALETTE["vermilion"], PALETTE["green"], PALETTE["purple"], PALETTE["amber"]]

    ax.axhspan(0.0, 0.5, color=PALETTE["green"], alpha=0.09, zorder=1)
    ax.axhline(2.14, color=PALETTE["vermilion"], lw=1.25, ls="--", zorder=2)

    rng = np.random.default_rng(7)
    for i, arr in enumerate(tilts):
        jit = rng.uniform(-0.18, 0.18, size=len(arr))
        ax.scatter(np.full_like(arr, x[i]) + jit, arr, s=11,
                   color=z_cols[i], alpha=0.38, linewidths=0, zorder=3)

    bp = ax.boxplot(
        tilts, positions=x, widths=0.40, patch_artist=True,
        showfliers=False,
        medianprops=dict(color="#111111", lw=1.7),
        whiskerprops=dict(color="#334155", lw=1.05),
        capprops=dict(color="#334155", lw=1.05),
        zorder=4,
    )
    for patch, col in zip(bp["boxes"], z_cols):
        patch.set_facecolor(col)
        patch.set_alpha(0.30)
        patch.set_edgecolor(col)
        patch.set_linewidth(1.25)

    # Uniform aligned row of stats cleanly above the 2.14 deg max line
    for i, (arr, r) in enumerate(zip(tilts, z5)):
        med = float(np.median(arr))
        hit = r["fire"] / r["total_targets"] * 100.0
        ax.text(
            x[i], 2.26,
            f"{med:.2f}°\n{hit:.1f}%",
            ha="center", va="bottom", fontsize=7.4,
            fontweight="bold" if i == 1 else "normal",
            color=PALETTE["vermilion"] if i == 1 else "#111111",
        )
    # Small left margin key explaining the two stacked rows (clean gap from Z1)
    ax.text(
        -0.84, 2.26, "中位\n命中", ha="left", va="bottom",
        fontsize=6.9, color="#64748B", fontweight="bold"
    )

    # Top banner callout well above the stat row (zero collision!)
    ax.text(
        0.52, 0.97, "全五区最大倾角 2.14°（远低于 6.0° 安全红线）",
        transform=ax.transAxes, ha="center", va="top",
        fontsize=7.5, fontweight="bold", color=PALETTE["vermilion"],
        bbox=dict(boxstyle="round,pad=0.22", fc="#FFF7ED", ec=PALETTE["vermilion"], lw=0.8),
    )

    ax.set_xticks(x)
    ax.set_xticklabels(zlabels)
    ax.set_xlim(-0.92, 4.55)
    ax.set_ylabel("抛投瞬时倾角 / (°)")
    ax.set_ylim(-0.05, 3.10)
    add_panel_label(ax, "(b)", x=-0.15, y=1.08)

    # ---- (c) Per-Zone Sorties Reduction + Cross-Track RMSE ----
    ax = axes[2]
    style_open_axes(ax, "y")
    s_old = np.array(g5["zone_sorties_old"], dtype=float)
    s_new = np.array(g5["zone_sorties_opt2b"], dtype=float)
    dn_rmse = np.array([r["dn_rmse_cm"] for r in z5])

    w = 0.34
    ax.bar(x - w / 2, s_old, w, color="#94A3B8", edgecolor="#334155", lw=0.6,
           hatch="///", label="基线架次 (共32)", zorder=3)
    ax.bar(x + w / 2, s_new, w, color=PALETTE["green"], edgecolor="#064E3B", lw=0.6,
           label="opt2b 架次 (共26)", zorder=3)

    for i in range(5):
        ax.text(x[i] - w / 2, s_old[i] + 0.25, f"{int(s_old[i])}", ha="center", va="bottom",
                fontsize=7.6, color="#475569")
        ax.text(x[i] + w / 2, s_new[i] + 0.25, f"{int(s_new[i])}", ha="center", va="bottom",
                fontsize=7.8, fontweight="bold", color="#065F46")

    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.spines["left"].set_visible(False)
    ax2.spines["right"].set_color(PALETTE["blue"])
    ax2.tick_params(axis="y", colors=PALETTE["blue"], direction="in")
    ax2.plot(
        x, dn_rmse, color=PALETTE["blue"], marker="s", markersize=5.6,
        lw=1.7, markerfacecolor="white", markeredgewidth=1.5,
        label="作业跨行 RMSE", zorder=5
    )
    for i, val in enumerate(dn_rmse):
        ax2.text(x[i], val + 0.09, f"{val:.2f}", ha="center", va="bottom",
                 fontsize=7.6, fontweight="bold", color=PALETTE["blue"],
                 bbox=dict(boxstyle="round,pad=0.06", fc="white", ec="none", alpha=0.80),
                 zorder=6)

    # Legend cleanly at upper-left; compact summary badge cleanly at upper-right
    ax.set_xticks(x)
    ax.set_xticklabels(zlabels)
    ax.set_ylabel("所需架次数 K / 次")
    ax2.set_ylabel("作业段跨行 RMSE / cm", color=PALETTE["blue"])
    ax.set_ylim(0, 18.8)
    ax2.set_ylim(0.0, 2.55)

    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", frameon=False, fontsize=7.2, handlelength=1.5)
    ax.text(
        0.99, 0.98,
        "总架次 -18.8%\n" + r"$a_{\max}$: 0.97~1.03 $\mathrm{m\cdot s^{-2}}$",
        transform=ax.transAxes, ha="right", va="top", fontsize=7.1, color="#1E293B",
        bbox=dict(boxstyle="round,pad=0.22", fc="#F8FAFC", ec="#94A3B8", lw=0.8),
    )
    add_panel_label(ax, "(c)", x=-0.15, y=1.08)

    save_both(fig, "fig4_5zones_opt2b_validation")


def main() -> None:
    setup_academic_style()
    data = json.loads(DATA_JSON.read_text(encoding="utf-8"))
    meta = json.loads(META_JSON.read_text(encoding="utf-8"))
    make_fig1(data, meta)
    make_fig2(data)
    make_fig3(data)
    make_fig4(data)
    print("All 4 figures regenerated cleanly.")


if __name__ == "__main__":
    main()
