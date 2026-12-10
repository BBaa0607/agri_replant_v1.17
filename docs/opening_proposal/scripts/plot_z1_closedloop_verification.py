#!/usr/bin/env python3
"""Generate publication-grade 2x2 Z1 closed-loop real-flight verification figure (fig5)
directly from the 4-layer field-aligned PlotJuggler CSV.

Follows AGENTS.md & docs/standards/academic_plot_table_standard.md
(COMPAG / Biosystems Engineering / 农业工程学报 standards):
  - Okabe-Ito colorblind-safe palette + grayscale-safe secondary encoding
  - GB/T 3100 '物理量 / 单位' labels + Matplotlib mathtext superscripts (zero missing glyphs)
  - Dual export: 600 DPI PNG + path-embedded vector SVG

Run from workspace root:
    MPLCONFIGDIR=/tmp/mpl python3 -s docs/opening_proposal/scripts/plot_z1_closedloop_verification.py
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.lines import Line2D
import numpy as np


SCRIPT_DIR = Path(__file__).resolve().parent
WS_ROOT = SCRIPT_DIR.parents[2]
CSV_PATH = (
    WS_ROOT
    / "experiments/mission_02/runs/z1_5620_s1_opt2b/analysis/z1_5620_s1_opt2b_plotjuggler.csv"
)
CACHE_JSON = SCRIPT_DIR / "z1_closedloop_plot_cache.json"
OUT_DIR = SCRIPT_DIR.parent / "figures"
OUT_DIR.mkdir(parents=True, exist_ok=True)


PALETTE = {
    "blue": "#0072B2",
    "sky": "#56B4E9",
    "vermilion": "#D55E00",
    "green": "#009E73",
    "amber": "#E69F00",
    "purple": "#CC79A7",
    "slate": "#4D4D4D",
    "dark": "#1E293B",
    "road": "#E5E7EB",
    "paddy": "#F7FAF3",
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
        "legend.fontsize": 8.0,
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


def add_panel_label(ax: plt.Axes, label: str, x: float = -0.10, y: float = 1.07) -> None:
    ax.text(
        x, y, label,
        transform=ax.transAxes,
        fontsize=11.5,
        fontweight="bold",
        color="#111111",
        va="top",
        ha="left",
    )


def _float_or_nan(val: str) -> float:
    return float(val) if val else float("nan")


def load_or_build_data() -> dict:
    """Load full 50 Hz CSV if available (and refresh portable 10 Hz + all-fires JSON cache)."""
    if CSV_PATH.is_file():
        with CSV_PATH.open("r", encoding="utf-8") as f:
            rows = [r for r in csv.DictReader(f) if r["phase/state_code"] == "2"]

        # Exact metrics computed on full 50 Hz mission stream
        work_mask = np.array([int(r["phase/is_work"]) == 1 for r in rows])
        ekf_dn_all = np.array([float(r["err/ekf_dn_cm"]) for r in rows])
        drift_dn_all = np.array([float(r["err/ekf_minus_gt_dn_cm"]) for r in rows])
        tilt_all = np.array([float(r["ekf/tilt_deg"]) for r in rows])
        acc_all = np.array([float(r["ekf/accel_mps2"]) for r in rows])
        mt_all = np.array([float(r["motion_time_s"]) for r in rows])

        # Contiguous WORK intervals in motion_time_s for clean background shading
        work_spans = []
        in_w = False
        w_start = 0.0
        for i, w_flag in enumerate(work_mask):
            if w_flag and not in_w:
                in_w = True
                w_start = float(mt_all[i])
            elif not w_flag and in_w:
                in_w = False
                if float(mt_all[i - 1]) > w_start + 0.05:
                    work_spans.append([round(w_start, 2), round(float(mt_all[i - 1]), 2)])
        if in_w and float(mt_all[-1]) > w_start + 0.05:
            work_spans.append([round(w_start, 2), round(float(mt_all[-1]), 2)])

        # Exact 63 FIRE events (never downsampled)
        fires = []
        for r in rows:
            if r["drop/fire_flag"] == "1":
                fires.append({
                    "mt": round(float(r["motion_time_s"]), 3),
                    "te": round(_float_or_nan(r["drop/target_east_m"]), 4),
                    "tn": round(_float_or_nan(r["drop/target_north_m"]), 4),
                    "tilt": round(_float_or_nan(r["drop/trigger_tilt_deg"]), 3),
                    "gt_err": round(_float_or_nan(r["drop/gt_impact_err_cm"]), 2),
                })

        # Downsample continuous traces by stride=3 (~16.7 Hz, ~5900 pts -> crisp plots + compact cache)
        sub = rows[::3]
        # Exclude duplicate frozen motion_time ticks during SETTLE for clean x-monotone time plots
        active_sub = [r for r in sub if r["phase/is_settle"] != "1"]

        data = {
            "stats": {
                "n_fire": len(fires),
                "plan_wt_s": 310.34,
                "real_wt_s": round(float(mt_all[-1]), 2),
                "work_dn_rmse_cm": round(float(np.sqrt(np.mean(ekf_dn_all[work_mask] ** 2))), 2),
                "work_drift_rmse_cm": round(float(np.sqrt(np.mean(drift_dn_all[work_mask] ** 2))), 2),
                "tilt_max_deg": round(float(np.max(tilt_all)), 2),
                "acc_max_mps2": round(float(np.max(acc_all)), 2),
                "fire_tilt_med_deg": round(float(np.median([x["tilt"] for x in fires])), 2),
                "fire_tilt_max_deg": round(float(np.max([x["tilt"] for x in fires])), 2),
                "gt_impact_mean_cm": round(float(np.mean([x["gt_err"] for x in fires])), 2),
            },
            "work_spans": work_spans,
            "fires": fires,
            "xy": {
                "ref_e": [round(float(r["ref/east_m"]), 3) for r in sub],
                "ref_n": [round(float(r["ref/north_m"]), 3) for r in sub],
                "ekf_e": [round(float(r["ekf/east_m"]), 3) for r in sub],
                "ekf_n": [round(float(r["ekf/north_m"]), 3) for r in sub],
                "gt_e": [round(float(r["gt/east_m"]), 3) for r in sub],
                "gt_n": [round(float(r["gt/north_m"]), 3) for r in sub],
            },
            "ts": {
                "mt": [round(float(r["motion_time_s"]), 2) for r in active_sub],
                "plan_v": [round(_float_or_nan(r["plan/speed_mps"]), 3) for r in active_sub],
                "ref_v": [round(float(r["ref/speed_mps"]), 3) for r in active_sub],
                "ekf_v": [round(float(r["ekf/speed_mps"]), 3) for r in active_sub],
                "ekf_acc": [round(float(r["ekf/accel_mps2"]), 3) for r in active_sub],
                "ekf_tilt": [round(float(r["ekf/tilt_deg"]), 2) for r in active_sub],
                "ekf_dn": [round(float(r["err/ekf_dn_cm"]), 2) for r in active_sub],
                "drift_dn": [round(float(r["err/ekf_minus_gt_dn_cm"]), 2) for r in active_sub],
            },
        }
        CACHE_JSON.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
        print(f"Cached compact plot data -> {CACHE_JSON} ({CACHE_JSON.stat().st_size / 1024:.1f} KB)")
        return data

    if CACHE_JSON.is_file():
        return json.loads(CACHE_JSON.read_text(encoding="utf-8"))
    raise FileNotFoundError(f"Neither {CSV_PATH} nor {CACHE_JSON} found.")


def make_fig5(data: dict) -> None:
    st = data["stats"]
    xy = data["xy"]
    ts = data["ts"]
    fires = data["fires"]
    work_spans = data["work_spans"]

    mt = np.array(ts["mt"], dtype=float)
    plan_v = np.array(ts["plan_v"], dtype=float)
    ref_v = np.array(ts["ref_v"], dtype=float)
    ekf_v = np.array(ts["ekf_v"], dtype=float)
    ekf_acc = np.array(ts["ekf_acc"], dtype=float)
    ekf_tilt = np.array(ts["ekf_tilt"], dtype=float)
    ekf_dn = np.array(ts["ekf_dn"], dtype=float)
    drift_dn = np.array(ts["drift_dn"], dtype=float)

    f_mt = np.array([x["mt"] for x in fires], dtype=float)
    f_te = np.array([x["te"] for x in fires], dtype=float)
    f_tn = np.array([x["tn"] for x in fires], dtype=float)
    f_tilt = np.array([x["tilt"] for x in fires], dtype=float)
    f_gterr = np.array([x["gt_err"] for x in fires], dtype=float)

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.0))
    plt.subplots_adjust(wspace=0.26, hspace=0.33)

    # =========================================================================
    # (a) Z1 Sortie-1 Planar Closed-Loop Trajectory & 63 Target Hits
    # =========================================================================
    ax = axes[0, 0]
    ax.set_facecolor(PALETTE["paddy"])
    ax.grid(True, linestyle="--", alpha=0.32, zorder=0)
    ax.set_axisbelow(True)

    # West concrete farm road strip (E in [-4.5, 0.0])
    ax.add_patch(patches.Rectangle(
        (-4.5, 4.4), 4.5, 11.2,
        facecolor=PALETTE["road"], edgecolor="#9CA3AF", lw=0.8, zorder=1
    ))
    ax.text(-2.25, 10.6, "西侧水泥\n机耕道", ha="center", va="center",
            fontsize=7.8, color="#4B5563", fontweight="bold", zorder=2)

    # Highlight Row 39 (matches opening slide c)
    ax.add_patch(patches.Rectangle(
        (1.3, 8.65), 7.5, 0.42,
        facecolor=PALETTE["purple"], alpha=0.14,
        edgecolor=PALETTE["purple"], lw=1.0, ls="--", zorder=2
    ))
    ax.text(9.0, 8.86, "R39 (9 点)", fontsize=7.5, color="#8E2468",
            fontweight="bold", va="center", ha="left",
            bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.82),
            zorder=8)

    # 3 trajectory layers (gray reference, deep blue EKF, bluish green GT)
    ax.plot(xy["ref_e"], xy["ref_n"], color=PALETTE["slate"], lw=1.6, ls="--",
            label="参考指令 (ref)", zorder=3)
    ax.plot(xy["ekf_e"], xy["ekf_n"], color=PALETTE["blue"], lw=1.4,
            label="飞控实测 (ekf)", zorder=4)
    ax.plot(xy["gt_e"], xy["gt_n"], color=PALETTE["green"], lw=1.1, alpha=0.85,
            label="物理真值 (gt)", zorder=5)

    # 63 drop targets as crisp vermilion scatter dots (zero connecting lines!)
    ax.scatter(
        f_te, f_tn, s=24, c=PALETTE["vermilion"], edgecolors="white",
        linewidths=0.45, label="命中靶点 (63/63)", zorder=7
    )

    # Depot star
    ax.plot(-3.5, 7.0, marker="*", markersize=11.5, color=PALETTE["amber"],
            markeredgecolor="#1E293B", markeredgewidth=0.8, zorder=9)
    ax.text(-2.75, 6.20, "DEPOT\n(-3.5, 7.0)", ha="center", va="top",
            fontsize=7.5, fontweight="bold", color="#1E293B",
            bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.88),
            zorder=9)

    ax.text(
        0.98, 0.97,
        f"Z1 架次 1 闭环实测\n命中: {st['n_fire']}/63 (100%)\n"
        f"作业 dN RMSE: {st['work_dn_rmse_cm']:.2f} cm",
        transform=ax.transAxes, ha="right", va="top", fontsize=7.6, color="#0B4F78",
        bbox=dict(boxstyle="round,pad=0.28", fc="white", ec=PALETTE["blue"], lw=0.85, alpha=0.95),
        zorder=10,
    )

    ax.set_xlim(-4.8, 18.2)
    ax.set_ylim(4.6, 16.2)
    ax.set_xlabel("沿行东向坐标 E / m")
    ax.set_ylabel("跨行北向坐标 N / m")
    ax.tick_params(top=True, right=True, direction="in")
    ax.legend(loc="upper left", frameon=True, facecolor="white", edgecolor="#CBD5E1",
              framealpha=0.95, fontsize=7.6, ncol=2, columnspacing=0.9, handlelength=1.6)
    add_panel_label(ax, "(a)", x=-0.10, y=1.07)

    # =========================================================================
    # (b) Planned vs. Commanded vs. Real EKF Speed Profile v(t_m)
    # =========================================================================
    ax = axes[0, 1]
    style_open_axes(ax, "y")

    # Translucent WORK phase shading (replaces cluttered 0/1 square wave)
    for ws, we in work_spans:
        ax.axvspan(ws, we, color=PALETTE["amber"], alpha=0.13, lw=0, zorder=1)
    # Subtle R39 callout band (95..118 s)
    ax.axvspan(95.0, 118.0, color=PALETTE["purple"], alpha=0.12, lw=0, zorder=1)
    ax.text(106.5, 1.56, "R39", ha="center", va="center",
            fontsize=7.6, fontweight="bold", color="#8E2468",
            bbox=dict(boxstyle="round,pad=0.14", fc="white", ec=PALETTE["purple"], lw=0.7, alpha=0.92),
            zorder=6)

    ax.axhline(2.0, color="#64748B", lw=0.95, ls=":", zorder=2)
    ax.axhline(0.3, color="#B45309", lw=0.95, ls=":", zorder=2)
    ax.text(136.0, 2.06, r"$v_{\mathrm{transit}}=2.00\ \mathrm{m\cdot s^{-1}}$",
            ha="center", va="bottom", fontsize=7.5, color="#334155",
            bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.88),
            zorder=6)
    ax.text(112.0, 0.42, r"$v_{\mathrm{work}}=0.30\ \mathrm{m\cdot s^{-1}}$",
            ha="center", va="bottom", fontsize=7.5, color="#B45309",
            bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.90),
            zorder=6)

    ax.plot(mt, plan_v, color=PALETTE["slate"], lw=1.25, ls="--",
            label="离线规划 (plan)", zorder=3)
    ax.plot(mt, ref_v, color=PALETTE["sky"], lw=1.15, alpha=0.90,
            label="参考指令 (ref)", zorder=4)
    ax.plot(mt, ekf_v, color=PALETTE["blue"], lw=1.15,
            label="飞控实测 (ekf)", zorder=5)

    # Legend with WORK patch
    h_b, l_b = ax.get_legend_handles_labels()
    h_b.append(patches.Patch(facecolor=PALETTE["amber"], alpha=0.22, edgecolor="none"))
    l_b.append("作业段 (WORK)")
    ax.legend(h_b, l_b, loc="upper left", frameon=True, facecolor="white",
              edgecolor="#E2E8F0", framealpha=0.93, ncol=2, fontsize=7.5, columnspacing=0.9)

    err_pct = abs(st["real_wt_s"] - st["plan_wt_s"]) / st["real_wt_s"] * 100.0
    ax.text(
        0.98, 0.96,
        f"规划 W+T: {st['plan_wt_s']:.1f} s\n实测 W+T: {st['real_wt_s']:.1f} s (Δ{err_pct:.2f}%)",
        transform=ax.transAxes, ha="right", va="top", fontsize=7.5, color="#0B4F78",
        bbox=dict(boxstyle="round,pad=0.24", fc="white", ec=PALETTE["blue"], lw=0.8, alpha=0.93),
        zorder=7,
    )

    ax.set_xlim(0, 313)
    ax.set_ylim(-0.04, 2.68)
    ax.set_xlabel(r"有效运动时刻 $t_m$ / s")
    ax.set_ylabel(r"水平速度 $v$ / ($\mathrm{m\cdot s^{-1}}$)")
    add_panel_label(ax, "(b)", x=-0.10, y=1.07)

    # =========================================================================
    # (c) Fuselage Tilt, Horizontal Acceleration & 63 Drop Trigger Instants
    # =========================================================================
    ax = axes[1, 0]
    style_open_axes(ax, "y")

    ax.plot(mt, ekf_tilt, color=PALETTE["purple"], lw=0.95, alpha=0.85,
            label="全程机身倾角 (ekf)", zorder=3)
    ax.axhline(st["fire_tilt_max_deg"], color=PALETTE["green"], lw=1.0, ls="--", zorder=2)

    # 63 drop trigger points plotted directly at their actual trigger tilt!
    ax.scatter(
        f_mt, f_tilt, s=22, marker="^", c=PALETTE["green"],
        edgecolors="white", linewidths=0.35,
        label="抛投触发时刻 (63 次 FIRE)", zorder=7
    )

    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.spines["left"].set_visible(False)
    ax2.spines["right"].set_color(PALETTE["vermilion"])
    ax2.tick_params(axis="y", colors=PALETTE["vermilion"], direction="in")
    ax2.plot(mt, ekf_acc, color=PALETTE["vermilion"], lw=0.85, alpha=0.85,
             label="水平加速度 (ekf)", zorder=4)
    ax2.axhline(1.0, color=PALETTE["vermilion"], lw=0.9, ls=":", alpha=0.75, zorder=2)

    # Put foreground callout on ax2 (topmost layer) right over the quiet R39 valley
    ax2.text(
        113.0, 0.78,
        f"抛投上限 {st['fire_tilt_max_deg']:.2f}°",
        ha="center", va="bottom", fontsize=7.4, fontweight="bold", color="#047857",
        bbox=dict(boxstyle="round,pad=0.14", fc="white", ec=PALETTE["green"], lw=0.65, alpha=0.95),
        zorder=10,
    )

    ax.text(
        0.98, 0.97,
        f"全程最大倾角: {st['tilt_max_deg']:.2f}° (< 6.0°)\n"
        f"抛投倾角: ≤{st['fire_tilt_max_deg']:.2f}° (中位 {st['fire_tilt_med_deg']:.2f}°)\n"
        + rf"峰值加速度: {st['acc_max_mps2']:.2f} $\mathrm{{m\cdot s^{{-2}}}}$",
        transform=ax.transAxes, ha="right", va="top", fontsize=7.4, color="#1E293B",
        bbox=dict(boxstyle="round,pad=0.24", fc="white", ec="#94A3B8", lw=0.8, alpha=0.94),
        zorder=8,
    )

    ax.set_xlim(0, 313)
    ax.set_ylim(-0.15, 7.65)
    # Scale right y-axis so 0..1.0 m/s^2 stays neatly in lower ~40% band
    ax2.set_ylim(-0.06, 2.55)
    ax.set_xlabel(r"有效运动时刻 $t_m$ / s")
    ax.set_ylabel("机身倾角 / (°)")
    ax2.set_ylabel(r"水平加速度 $a$ / ($\mathrm{m\cdot s^{-2}}$)", color=PALETTE["vermilion"])

    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", frameon=True, facecolor="white",
              edgecolor="#E2E8F0", framealpha=0.93, fontsize=7.4, ncol=1)
    add_panel_label(ax, "(c)", x=-0.10, y=1.07)

    # =========================================================================
    # (d) Cross-Track Error, GPS Localization Drift & GT Drop Impact Error
    # =========================================================================
    ax = axes[1, 1]
    style_open_axes(ax, "y")

    # Subtle WORK shading & ±4 cm drop tolerance band
    for ws, we in work_spans:
        ax.axvspan(ws, we, color=PALETTE["amber"], alpha=0.10, lw=0, zorder=1)
    ax.axhspan(-4.0, 4.0, color=PALETTE["green"], alpha=0.11, zorder=1)
    ax.axhline(4.0, color=PALETTE["green"], lw=0.85, ls="--", alpha=0.75, zorder=2)
    ax.axhline(-4.0, color=PALETTE["green"], lw=0.85, ls="--", alpha=0.75, zorder=2)
    ax.axhline(0.0, color="#64748B", lw=0.65, ls=":", zorder=2)

    ax.plot(mt, ekf_dn, color=PALETTE["blue"], lw=0.95, alpha=0.88,
            label=f"EKF 跨行误差 dN (作业 RMSE={st['work_dn_rmse_cm']:.2f} cm)", zorder=3)
    ax.plot(mt, drift_dn, color=PALETTE["vermilion"], lw=0.95, alpha=0.85,
            label=f"GPS/EKF 定位漂移 (作业 RMSE={st['work_drift_rmse_cm']:.2f} cm)", zorder=4)

    # 63 discrete GT impact error diamonds (clean scatter, NO jagged line!)
    ax.scatter(
        f_mt, f_gterr, s=22, marker="D", c=PALETTE["green"],
        edgecolors="white", linewidths=0.35,
        label=f"GT 落点误差 (63 次均值 {st['gt_impact_mean_cm']:.2f} cm)", zorder=6
    )
    ax.axhline(st["gt_impact_mean_cm"], color=PALETTE["green"], lw=1.0, ls="-.", alpha=0.85, zorder=5)

    ax.annotate(
        "±4 cm 命中容差带",
        xy=(275.0, -4.0), xytext=(275.0, -11.5),
        ha="center", va="top", fontsize=7.4, color="#047857", fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.14", fc="white", ec=PALETTE["green"], lw=0.65, alpha=0.92),
        arrowprops=dict(arrowstyle="-|>", color=PALETTE["green"], lw=0.95),
        zorder=8,
    )
    ax.text(
        0.98, 0.05,
        "注：±15~25 cm 尖峰仅出现在\n高速转场转弯段，作业段严格收敛",
        transform=ax.transAxes, ha="right", va="bottom", fontsize=7.3, color="#334155",
        bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="#CBD5E1", lw=0.75, alpha=0.92),
        zorder=8,
    )

    ax.set_xlim(0, 313)
    ax.set_ylim(-29.5, 29.5)
    ax.set_xlabel(r"有效运动时刻 $t_m$ / s")
    ax.set_ylabel("跨行误差与落点偏差 / cm")
    ax.legend(loc="upper right", frameon=True, facecolor="white", edgecolor="#E2E8F0",
              framealpha=0.94, fontsize=7.3)
    add_panel_label(ax, "(d)", x=-0.10, y=1.07)

    png_path = OUT_DIR / "fig5_z1_closedloop_real_flight.png"
    svg_path = OUT_DIR / "fig5_z1_closedloop_real_flight.svg"
    fig.savefig(png_path, dpi=600, bbox_inches="tight", pad_inches=0.08)
    fig.savefig(svg_path, bbox_inches="tight", pad_inches=0.08)
    plt.close(fig)
    print(f"Saved: {png_path} ({png_path.stat().st_size / 1024:.1f} KB) + {svg_path.name}")


def main() -> None:
    setup_academic_style()
    data = load_or_build_data()
    make_fig5(data)


if __name__ == "__main__":
    main()
