#!/usr/bin/env python3
"""Export 4-layer field-aligned flight data (plan / ref / sp / ekf / gt + phase + drops)
into a single PlotJuggler-ready CSV.

Layers unified on one ``time_s`` axis in Field ENU coordinates (east_m, north_m, alt_m):
  1. ``plan/*``  : Offline C++/RouteFollower predicted trajectory & speed profile
                   (paused cleanly during SETTLE so it aligns directly with flight time).
  2. ``ref/*``   : 20 Hz Offboard commanded reference (from ``execution/offboard_flight.csv``).
     ``sp/*``    : PX4 ULog ``trajectory_setpoint`` transformed into field coordinates.
  3. ``ekf/*``   : PX4 ULog ``vehicle_local_position`` + ``vehicle_attitude`` + motors + battery.
  4. ``gt/*``    : Gazebo ``vehicle_local_position_groundtruth`` + attitude (NaN on real flights).
  +  ``err/*``   : Pre-computed EKF/GT tracking errors and EKF-GT localization drift (cm).
  +  ``phase/*`` : Numeric state & phase codes + WORK/TRANSIT/SETTLE indicator flags.
  +  ``drop/*``  : Aligned FIRE/MISSED impulses, cumulative count, target XY, tilt & GT impact error.

Usage:
    python3 tools/export_plotjuggler_csv.py experiments/mission_02/runs/z1_5620_s1_opt2b
    python3 tools/export_plotjuggler_csv.py experiments/mission_02/runs/z2_5620_s1_opt2b --rate-hz 50
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np
from pyulog import ULog
import yaml


WS_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WS_ROOT / "src" / "agri_replant_bridge"))
from agri_replant_bridge.mission_control import (  # noqa: E402
    MissionWaypoint,
    RouteFollower,
    build_flyby_route,
)


STATE_CODES: Dict[str, int] = {
    "PRESTREAM": 0,
    "WAIT_OFFBOARD": 0,
    "ARMING": 0,
    "TAKEOFF": 1,
    "MISSION": 2,
    "RETURN_TO_DEPOT": 3,
    "LANDING": 3,
    "LAND": 3,
    "COMPLETE": 4,
    "ABORT": -1,
}

PHASE_CODES: Dict[str, int] = {
    "": 0,
    "NONE": 0,
    "TRANSIT": 1,
    "SETTLE": 2,
    "WORK": 3,
}

PROFILE_YAML_MAP: Dict[str, str] = {
    "default": "offboard_params.yaml",
    "x500": "offboard_params.yaml",
    "5620": "offboard_params_heavy_x13.yaml",
    "gz_5620": "offboard_params_heavy_x13.yaml",
    "heavy_x13": "offboard_params_heavy_x13.yaml",
}


def load_csv(path: Path) -> List[dict]:
    with path.open("r", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def load_experiment_meta(run_dir: Path) -> dict:
    exp_path = run_dir / "experiment.yaml"
    if not exp_path.is_file():
        return {}
    text = exp_path.read_text(encoding="utf-8")
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return yaml.safe_load(text) or {}


def resolve_dynamics_params(run_dir: Path, meta: dict) -> dict:
    """Resolve effective RouteFollower dynamics matching closed_loop.launch.py."""
    launch_args = (meta.get("launch") or {}).get("arguments") or {}
    if not launch_args:
        for parent_key, sub_key in (("run", "launch_args"), ("last_run", "launch_args"), ("execution", "launch_args")):
            cand = (meta.get(parent_key) or {}).get(sub_key)
            if isinstance(cand, dict) and cand:
                launch_args = cand
                break

    profile_key = str(launch_args.get("vehicle_profile", "default")).strip().lower() or "default"
    cfg_name = PROFILE_YAML_MAP.get(profile_key, "offboard_params.yaml")
    bridge_cfg = WS_ROOT / "src" / "agri_replant_bridge" / "config" / cfg_name
    local_cfg = run_dir / "config" / "offboard_params.yaml"
    cfg_path = bridge_cfg if bridge_cfg.is_file() else local_cfg

    params: dict = {}
    if cfg_path.is_file():
        raw = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
        params = dict(raw.get("agri_replant_offboard", {}).get("ros__parameters", {}))

    def _f(name: str, default: float) -> float:
        val = launch_args.get(name, params.get(name, default))
        if isinstance(val, str) and val.strip().lower() in ("", "auto"):
            val = params.get(name, default)
        return float(val)

    traj = str(launch_args.get("trajectory_profile", "")).strip().lower()
    if not traj or traj == "auto":
        traj = str(params.get("trajectory_profile", "quintic")).strip().lower()

    return {
        "sortie_id": int(launch_args.get("sortie_id", 1)),
        "depot_e": float(launch_args.get("depot_x_m", 0.0)),
        "depot_n": float(launch_args.get("depot_y_m", 0.0)),
        "alt_m": _f("flight_altitude_m", 2.0),
        "row_axis": str(launch_args.get("row_axis", "east")).strip().lower(),
        "fmin": _f("field_min_along_m", -100.0),
        "fmax": _f("field_max_along_m", 100.0),
        "gap": _f("work_gap_threshold_m", 0.3),
        "work_lead": float(params.get("work_lead_distance_m", 0.1)),
        "profile": traj,
        "vw": _f("work_speed_mps", 0.3),
        "vt": _f("transit_speed_mps", 2.0),
        "aw": float(params.get("work_accel_mps2", 0.5)),
        "at": float(params.get("transit_accel_mps2", 2.0)),
        "jw": float(params.get("jerk_limit_mps3", 2.0)),
        "jt": float(params.get("transit_jerk_limit_mps3", 4.0)),
        "alat": float(params.get("work_lateral_accel_limit_mps2", 0.0)),
    }


def quat_to_euler_tilt_deg(
    qw: np.ndarray, qx: np.ndarray, qy: np.ndarray, qz: np.ndarray
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Convert PX4 NED quaternion (w,x,y,z) to (roll_deg, pitch_deg, yaw_deg, tilt_deg)."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = np.degrees(np.arctan2(sinr_cosp, cosr_cosp))

    sinp = np.clip(2.0 * (qw * qy - qz * qx), -1.0, 1.0)
    pitch = np.degrees(np.arcsin(sinp))

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = np.degrees(np.arctan2(siny_cosp, cosy_cosp))

    # Exact total tilt angle from vertical: cos(tilt) = 1 - 2*(qx^2 + qy^2)
    cos_tilt = np.clip(1.0 - 2.0 * (qx * qx + qy * qy), -1.0, 1.0)
    tilt = np.degrees(np.arccos(cos_tilt))
    return roll, pitch, yaw, tilt


def align_ros_to_ulog(
    t_ros: np.ndarray,
    e_ros: np.ndarray,
    d_ros: np.ndarray,
    t_lp: np.ndarray,
    e_lp: np.ndarray,
    z_lp: np.ndarray,
) -> Tuple[float, float]:
    """Find exact dt_align = t_ros - t_ulog (seconds) by matching takeoff + East trajectory."""
    # Coarse estimate from first climb past 0.5 m altitude
    i0 = int(np.argmax(-d_ros > 0.5))
    j0 = int(np.argmax(-z_lp > 0.5))
    dt0 = float(t_ros[i0] - t_lp[j0])

    # Remove constant offset before comparing trajectories
    e_ros_rel = e_ros - e_ros[0]
    e_lp_rel = e_lp - e_lp[0]

    # Coarse search +/- 2.0 s at 10 ms step, then fine search +/- 50 ms at 0.5 ms step
    best_rmse = float("inf")
    best_dt = dt0
    for off in np.linspace(-2.0, 2.0, 401):
        cand = dt0 + float(off)
        interp_e = np.interp(t_ros - cand, t_lp, e_lp_rel)
        rmse = float(np.sqrt(np.mean((e_ros_rel - interp_e) ** 2)))
        if rmse < best_rmse:
            best_rmse = rmse
            best_dt = cand

    fine_center = best_dt
    for off in np.linspace(-0.05, 0.05, 201):
        cand = fine_center + float(off)
        interp_e = np.interp(t_ros - cand, t_lp, e_lp_rel)
        rmse = float(np.sqrt(np.mean((e_ros_rel - interp_e) ** 2)))
        if rmse < best_rmse:
            best_rmse = rmse
            best_dt = cand

    return best_dt, best_rmse


def interp_with_nans(t_out: np.ndarray, t_src: np.ndarray, y_src: np.ndarray) -> np.ndarray:
    """Interpolate a 1D array onto t_out, preserving NaN gaps and out-of-range regions."""
    out = np.full_like(t_out, np.nan, dtype=float)
    valid = np.isfinite(y_src)
    if np.count_nonzero(valid) < 2:
        return out
    tv = t_src[valid]
    yv = y_src[valid]
    # Only fill inside valid range and where nearest sample is within 0.5 s (avoid bridging huge NaN gaps)
    idx = np.searchsorted(tv, t_out)
    in_bounds = (t_out >= tv[0]) & (t_out <= tv[-1])
    idx_hi = np.clip(idx, 1, len(tv) - 1)
    idx_lo = idx_hi - 1
    gap = tv[idx_hi] - tv[idx_lo]
    ok = in_bounds & (gap <= 1.0)
    out[ok] = np.interp(t_out[ok], tv, yv)
    return out


def build_plan_follower(run_dir: Path, dyn: dict) -> Optional[RouteFollower]:
    """Reconstruct exact Layer-1 offline RouteFollower from planning/route_waypoints.csv."""
    plan_csv = run_dir / "planning" / "route_waypoints.csv"
    if not plan_csv.is_file():
        return None
    rows = load_csv(plan_csv)
    s_rows = [r for r in rows if int(r["sortie_id"]) == dyn["sortie_id"]]
    if not s_rows:
        return None
    raw_wps = [
        MissionWaypoint(
            i,
            r["node_id"],
            r["kind"],
            int(r["row_id"]),
            float(r["x_m"]),
            float(r["y_m"]),
            dyn["alt_m"],
        )
        for i, r in enumerate(s_rows)
    ]
    ex_wps = build_flyby_route(
        raw_wps,
        dyn["work_lead"],
        dyn["fmin"],
        dyn["fmax"],
        preserve_order=True,
        work_gap_threshold=dyn["gap"],
        row_axis=dyn["row_axis"],
    )
    return RouteFollower(
        ex_wps,
        dyn["vw"],
        dyn["vt"],
        dyn["aw"],
        dyn["at"],
        dyn["jw"],
        1.0,
        0.8,
        dyn["jt"],
        trajectory_profile=dyn["profile"],
        work_lateral_accel_limit=dyn["alat"],
    )


def evaluate_plan_at_times(
    follower: Optional[RouteFollower],
    motion_t: np.ndarray,
    is_active_motion: np.ndarray,
) -> Dict[str, np.ndarray]:
    """Evaluate Layer-1 planned (east, north, ve, vn, speed, accel, is_work) at cumulative motion_t."""
    n = len(motion_t)
    out = {
        "east_m": np.full(n, np.nan),
        "north_m": np.full(n, np.nan),
        "ve_mps": np.full(n, np.nan),
        "vn_mps": np.full(n, np.nan),
        "speed_mps": np.full(n, np.nan),
        "accel_mps2": np.full(n, np.nan),
        "is_work": np.zeros(n, dtype=float),
    }
    if follower is None or not follower.legs:
        return out

    # Precompute cumulative leg start times
    leg_starts = np.zeros(len(follower.legs), dtype=float)
    acc_t = 0.0
    for idx, leg in enumerate(follower.legs):
        leg_starts[idx] = acc_t
        acc_t += leg.duration
    total_plan_t = acc_t

    for i in range(n):
        mt = float(motion_t[i])
        if mt < 0.0:
            continue
        if mt >= total_plan_t:
            last = follower.route[-1]
            out["east_m"][i] = last.east
            out["north_m"][i] = last.north
            out["ve_mps"][i] = 0.0
            out["vn_mps"][i] = 0.0
            out["speed_mps"][i] = 0.0
            out["accel_mps2"][i] = 0.0
            continue

        li = int(np.searchsorted(leg_starts, mt, side="right")) - 1
        li = max(0, min(li, len(follower.legs) - 1))
        follower.leg_index = li
        follower.leg_time = max(0.0, mt - leg_starts[li])
        samp = follower.sample()
        out["east_m"][i] = samp.east
        out["north_m"][i] = samp.north
        if is_active_motion[i]:
            out["ve_mps"][i] = samp.ve
            out["vn_mps"][i] = samp.vn
            out["speed_mps"][i] = math.hypot(samp.ve, samp.vn)
            out["accel_mps2"][i] = math.hypot(samp.ae, samp.an)
            out["is_work"][i] = 1.0 if samp.phase == "WORK" else 0.0
        else:
            # Paused during SETTLE / TAKEOFF / LANDING so plan stays synced with real flight clock
            out["ve_mps"][i] = 0.0
            out["vn_mps"][i] = 0.0
            out["speed_mps"][i] = 0.0
            out["accel_mps2"][i] = 0.0
            out["is_work"][i] = 0.0
    return out


def fmt_val(v: float, ndigits: int = 5) -> str:
    # Empty cells are skipped cleanly by PlotJuggler DataLoadCSV (Qt5 QString::toDouble
    # rejects literal "nan" strings and would demote sparse columns to non-numeric).
    if not math.isfinite(v):
        return ""
    return f"{v:.{ndigits}f}"


def export_run(run_dir: Path, out_csv: Path, rate_hz: float) -> None:
    run_dir = run_dir.resolve()
    ulog_path = run_dir / "px4" / "flight.ulg"
    flight_csv = run_dir / "execution" / "offboard_flight.csv"
    drops_csv = run_dir / "execution" / "drop_events.csv"

    if not ulog_path.is_file():
        raise FileNotFoundError(f"缺少 PX4 ULog 文件: {ulog_path}")
    if not flight_csv.is_file():
        raise FileNotFoundError(f"缺少 Offboard 执行日志: {flight_csv}")

    meta = load_experiment_meta(run_dir)
    dyn = resolve_dynamics_params(run_dir, meta)

    # 1. Load ROS execution logs
    fl_rows = load_csv(flight_csv)
    t_ros = np.array([int(r["timestamp_us"]) * 1e-6 for r in fl_rows], dtype=float)
    fl_e = np.array([float(r["east_m"]) for r in fl_rows], dtype=float)
    fl_n = np.array([float(r["north_m"]) for r in fl_rows], dtype=float)
    fl_d = np.array([float(r["down_m"]) for r in fl_rows], dtype=float)
    ref_e = np.array([float(r["reference_east_m"]) for r in fl_rows], dtype=float)
    ref_n = np.array([float(r["reference_north_m"]) for r in fl_rows], dtype=float)
    ref_ve = np.array([float(r["reference_ve_mps"]) for r in fl_rows], dtype=float)
    ref_vn = np.array([float(r["reference_vn_mps"]) for r in fl_rows], dtype=float)
    ref_ae = np.array([float(r["reference_ae_mps2"]) for r in fl_rows], dtype=float)
    ref_an = np.array([float(r["reference_an_mps2"]) for r in fl_rows], dtype=float)
    fl_state = np.array([STATE_CODES.get(r["state"].strip(), 0) for r in fl_rows], dtype=int)
    fl_phase = np.array([PHASE_CODES.get(r["phase"].strip(), 0) for r in fl_rows], dtype=int)
    fl_wp = np.array([int(r["waypoint_index"]) for r in fl_rows], dtype=int)

    # 2. Load PX4 ULog topics
    wanted_topics = [
        "vehicle_local_position",
        "vehicle_local_position_groundtruth",
        "trajectory_setpoint",
        "vehicle_attitude",
        "vehicle_attitude_groundtruth",
        "actuator_motors",
        "battery_status",
    ]
    ulog = ULog(str(ulog_path), wanted_topics)
    topic_map = {}
    for d in ulog.data_list:
        if d.multi_id == 0 and d.name not in topic_map:
            topic_map[d.name] = d.data

    lp = topic_map["vehicle_local_position"]
    t_lp = lp["timestamp"].astype(float) * 1e-6
    lp_e_raw = lp["y"].astype(float)
    lp_n_raw = lp["x"].astype(float)
    lp_z_raw = lp["z"].astype(float)

    # 3. Exact clock & depot coordinate alignment
    dt_align, align_rmse_m = align_ros_to_ulog(t_ros, fl_e, fl_d, t_lp, lp_e_raw, lp_z_raw)
    t_ros_in_ulog = t_ros - dt_align

    # Exact depot offset matching offboard_tracker's align_depot_to_initial_position
    mission_mask = fl_state == 2
    if np.count_nonzero(mission_mask) < 10:
        mission_mask = np.ones_like(fl_state, dtype=bool)
    lp_e_at_ros = np.interp(t_ros_in_ulog[mission_mask], t_lp, lp_e_raw)
    lp_n_at_ros = np.interp(t_ros_in_ulog[mission_mask], t_lp, lp_n_raw)
    offset_e = float(np.median(fl_e[mission_mask] - lp_e_at_ros))
    offset_n = float(np.median(fl_n[mission_mask] - lp_n_at_ros))
    res_e_cm = float(np.sqrt(np.mean((fl_e[mission_mask] - (lp_e_at_ros + offset_e)) ** 2)) * 100.0)
    res_n_cm = float(np.sqrt(np.mean((fl_n[mission_mask] - (lp_n_at_ros + offset_n)) ** 2)) * 100.0)

    # Define uniform output time grid in ULog clock covering entire ROS offboard execution
    t_takeoff_candidates = t_ros_in_ulog[fl_state == 1]
    t_zero = float(t_takeoff_candidates[0]) if len(t_takeoff_candidates) else float(t_ros_in_ulog[0])
    t_start = float(t_ros_in_ulog[0])
    t_end = float(t_ros_in_ulog[-1])
    dt_grid = 1.0 / rate_hz
    t_grid = np.arange(t_start, t_end + 1e-9, dt_grid, dtype=float)
    time_s = t_grid - t_zero
    n_rows = len(t_grid)

    # 4. Resample Layer 2a: 20 Hz Offboard reference + phase (nearest-previous for discrete codes)
    ref_e_g = np.interp(t_grid, t_ros_in_ulog, ref_e)
    ref_n_g = np.interp(t_grid, t_ros_in_ulog, ref_n)
    ref_ve_g = np.interp(t_grid, t_ros_in_ulog, ref_ve)
    ref_vn_g = np.interp(t_grid, t_ros_in_ulog, ref_vn)
    ref_spd_g = np.hypot(ref_ve_g, ref_vn_g)
    ref_ae_g = np.interp(t_grid, t_ros_in_ulog, ref_ae)
    ref_an_g = np.interp(t_grid, t_ros_in_ulog, ref_an)
    ref_acc_g = np.hypot(ref_ae_g, ref_an_g)

    ros_idx = np.clip(np.searchsorted(t_ros_in_ulog, t_grid, side="right") - 1, 0, len(t_ros_in_ulog) - 1)
    state_g = fl_state[ros_idx]
    phase_g = fl_phase[ros_idx]
    wp_g = fl_wp[ros_idx]
    is_work_g = (phase_g == 3).astype(float)
    is_settle_g = (phase_g == 2).astype(float)
    is_transit_g = (phase_g == 1).astype(float)

    # Cumulative active WORK+TRANSIT motion clock for Layer-1 plan alignment
    active_motion_mask = (state_g == 2) & ((phase_g == 1) | (phase_g == 3))
    motion_t = np.full(n_rows, -1.0, dtype=float)
    acc_m = 0.0
    started_mission = False
    for i in range(n_rows):
        if state_g[i] == 2:
            started_mission = True
        if started_mission:
            if i > 0 and active_motion_mask[i]:
                acc_m += dt_grid
            motion_t[i] = acc_m

    # 5. Evaluate Layer 1: Offline RouteFollower plan
    follower = build_plan_follower(run_dir, dyn)
    plan_data = evaluate_plan_at_times(follower, motion_t, active_motion_mask)

    # 6. Resample Layer 2b: PX4 ULog trajectory_setpoint in field coordinates
    if "trajectory_setpoint" in topic_map:
        sp = topic_map["trajectory_setpoint"]
        t_sp = sp["timestamp"].astype(float) * 1e-6
        sp_e_g = interp_with_nans(t_grid, t_sp, sp["position[1]"].astype(float) + offset_e)
        sp_n_g = interp_with_nans(t_grid, t_sp, sp["position[0]"].astype(float) + offset_n)
        sp_alt_g = interp_with_nans(t_grid, t_sp, -sp["position[2]"].astype(float))
        sp_ve_g = interp_with_nans(t_grid, t_sp, sp["velocity[1]"].astype(float))
        sp_vn_g = interp_with_nans(t_grid, t_sp, sp["velocity[0]"].astype(float))
        sp_spd_g = np.hypot(sp_ve_g, sp_vn_g)
    else:
        sp_e_g = sp_n_g = sp_alt_g = sp_ve_g = sp_vn_g = sp_spd_g = np.full(n_rows, np.nan)

    # 7. Resample Layer 3: PX4 EKF state + attitude + motors + battery in field coordinates
    ekf_e_g = np.interp(t_grid, t_lp, lp_e_raw + offset_e)
    ekf_n_g = np.interp(t_grid, t_lp, lp_n_raw + offset_n)
    ekf_alt_g = np.interp(t_grid, t_lp, -lp_z_raw)
    ekf_ve_g = np.interp(t_grid, t_lp, lp["vy"].astype(float))
    ekf_vn_g = np.interp(t_grid, t_lp, lp["vx"].astype(float))
    ekf_vz_g = np.interp(t_grid, t_lp, -lp["vz"].astype(float))
    ekf_spd_g = np.hypot(ekf_ve_g, ekf_vn_g)
    ekf_ae_g = np.interp(t_grid, t_lp, lp["ay"].astype(float))
    ekf_an_g = np.interp(t_grid, t_lp, lp["ax"].astype(float))
    ekf_acc_g = np.hypot(ekf_ae_g, ekf_an_g)

    att = topic_map["vehicle_attitude"]
    t_att = att["timestamp"].astype(float) * 1e-6
    r_d, p_d, y_d, tilt_d = quat_to_euler_tilt_deg(
        att["q[0]"].astype(float),
        att["q[1]"].astype(float),
        att["q[2]"].astype(float),
        att["q[3]"].astype(float),
    )
    ekf_roll_g = np.interp(t_grid, t_att, r_d)
    ekf_pitch_g = np.interp(t_grid, t_att, p_d)
    ekf_yaw_g = np.interp(t_grid, t_att, y_d)
    ekf_tilt_g = np.interp(t_grid, t_att, tilt_d)

    if "actuator_motors" in topic_map:
        mot = topic_map["actuator_motors"]
        t_mot = mot["timestamp"].astype(float) * 1e-6
        m_mean = np.nanmean(
            np.vstack([mot[f"control[{k}]"].astype(float) for k in range(4)]), axis=0
        )
        ekf_mot_g = np.interp(t_grid, t_mot, m_mean)
    else:
        ekf_mot_g = np.full(n_rows, np.nan)

    if "battery_status" in topic_map:
        bat = topic_map["battery_status"]
        t_bat = bat["timestamp"].astype(float) * 1e-6
        ekf_bat_g = np.interp(t_grid, t_bat, bat["voltage_v"].astype(float))
    else:
        ekf_bat_g = np.full(n_rows, np.nan)

    # 8. Resample Layer 4: Gazebo Ground Truth (if present in SITL ULog)
    has_gt = "vehicle_local_position_groundtruth" in topic_map
    if has_gt:
        gt = topic_map["vehicle_local_position_groundtruth"]
        t_gt = gt["timestamp"].astype(float) * 1e-6
        gt_e_raw = gt["y"].astype(float)
        gt_n_raw = gt["x"].astype(float)
        # Auto-detect whether GT is already in field coords (mission_02) or spawn-relative
        dist_to_depot = math.hypot(gt_e_raw[0] - dyn["depot_e"], gt_n_raw[0] - dyn["depot_n"])
        dist_to_zero = math.hypot(gt_e_raw[0], gt_n_raw[0])
        if dist_to_depot <= dist_to_zero + 0.5:
            gt_off_e, gt_off_n = 0.0, 0.0
        else:
            gt_off_e = dyn["depot_e"] - float(gt_e_raw[0])
            gt_off_n = dyn["depot_n"] - float(gt_n_raw[0])

        gt_e_g = np.interp(t_grid, t_gt, gt_e_raw + gt_off_e)
        gt_n_g = np.interp(t_grid, t_gt, gt_n_raw + gt_off_n)
        gt_alt_g = np.interp(t_grid, t_gt, -gt["z"].astype(float))
        gt_ve_g = np.interp(t_grid, t_gt, gt["vy"].astype(float))
        gt_vn_g = np.interp(t_grid, t_gt, gt["vx"].astype(float))
        gt_spd_g = np.hypot(gt_ve_g, gt_vn_g)

        if "vehicle_attitude_groundtruth" in topic_map:
            gatt = topic_map["vehicle_attitude_groundtruth"]
            t_gatt = gatt["timestamp"].astype(float) * 1e-6
            _, _, _, gtilt = quat_to_euler_tilt_deg(
                gatt["q[0]"].astype(float),
                gatt["q[1]"].astype(float),
                gatt["q[2]"].astype(float),
                gatt["q[3]"].astype(float),
            )
            gt_tilt_g = np.interp(t_grid, t_gatt, gtilt)
        else:
            gt_tilt_g = np.full(n_rows, np.nan)
    else:
        gt_off_e = gt_off_n = 0.0
        gt_e_g = gt_n_g = gt_alt_g = gt_ve_g = gt_vn_g = gt_spd_g = gt_tilt_g = np.full(n_rows, np.nan)

    # 9. Tracking & localization errors (cm)
    err_ekf_de = (ekf_e_g - ref_e_g) * 100.0
    err_ekf_dn = (ekf_n_g - ref_n_g) * 100.0
    err_ekf_xy = np.hypot(err_ekf_de, err_ekf_dn)

    err_gt_de = (gt_e_g - ref_e_g) * 100.0
    err_gt_dn = (gt_n_g - ref_n_g) * 100.0
    err_gt_xy = np.hypot(err_gt_de, err_gt_dn)

    err_drift_de = (ekf_e_g - gt_e_g) * 100.0
    err_drift_dn = (ekf_n_g - gt_n_g) * 100.0
    err_drift_xy = np.hypot(err_drift_de, err_drift_dn)

    # 10. Align drop_events.csv (FIRE / MISSED) onto nearest grid sample
    drop_fire = np.zeros(n_rows, dtype=float)
    drop_miss = np.zeros(n_rows, dtype=float)
    drop_cum = np.zeros(n_rows, dtype=float)
    drop_tid = np.full(n_rows, np.nan)
    drop_te = np.full(n_rows, np.nan)
    drop_tn = np.full(n_rows, np.nan)
    drop_tilt = np.full(n_rows, np.nan)
    drop_pred_err = np.full(n_rows, np.nan)
    drop_gt_err = np.full(n_rows, np.nan)

    n_fire = 0
    n_miss = 0
    if drops_csv.is_file():
        drop_rows = load_csv(drops_csv)
        fire_indices: List[int] = []
        for dr in drop_rows:
            ev = dr.get("event", "").strip().upper()
            if ev not in ("FIRE", "MISSED"):
                continue
            t_ev_ulog = int(dr["timestamp_us"]) * 1e-6 - dt_align
            idx = int(np.argmin(np.abs(t_grid - t_ev_ulog)))
            te = float(dr["target_east_m"]) if dr.get("target_east_m") else math.nan
            tn = float(dr["target_north_m"]) if dr.get("target_north_m") else math.nan
            tid = float(dr["target_id"]) if dr.get("target_id") else math.nan
            drop_tid[idx] = tid
            drop_te[idx] = te
            drop_tn[idx] = tn
            if dr.get("trigger_tilt_deg"):
                drop_tilt[idx] = float(dr["trigger_tilt_deg"])
            if ev == "FIRE":
                n_fire += 1
                drop_fire[idx] = 1.0
                fire_indices.append(idx)
                if dr.get("predicted_east_m") and dr.get("predicted_north_m") and math.isfinite(te):
                    pe = float(dr["predicted_east_m"])
                    pn = float(dr["predicted_north_m"])
                    drop_pred_err[idx] = math.hypot(pe - te, pn - tn) * 100.0
                if has_gt and math.isfinite(te):
                    ge = float(np.interp(t_ev_ulog, t_gt, gt_e_raw + gt_off_e))
                    gn = float(np.interp(t_ev_ulog, t_gt, gt_n_raw + gt_off_n))
                    gz = float(np.interp(t_ev_ulog, t_gt, -gt["z"].astype(float)))
                    gve = float(np.interp(t_ev_ulog, t_gt, gt["vy"].astype(float)))
                    gvn = float(np.interp(t_ev_ulog, t_gt, gt["vx"].astype(float)))
                    tfl = math.sqrt(2.0 * max(0.0, gz) / 9.80665)
                    drop_gt_err[idx] = math.hypot(ge + gve * tfl - te, gn + gvn * tfl - tn) * 100.0
            else:
                n_miss += 1
                drop_miss[idx] = 1.0

        # Cumulative fire count curve
        c = 0
        fire_set = set(fire_indices)
        # Handle multiple drops landing on same grid tick safely via direct cumsum of fire events
        fire_counts_per_tick = np.zeros(n_rows, dtype=int)
        for fi in fire_indices:
            fire_counts_per_tick[fi] += 1
        drop_cum = np.cumsum(fire_counts_per_tick).astype(float)

    # 11. Write PlotJuggler-ready CSV
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    headers = [
        "time_s",
        "ulog_time_s",
        "motion_time_s",
        # Layer 1: Offline plan
        "plan/east_m",
        "plan/north_m",
        "plan/ve_mps",
        "plan/vn_mps",
        "plan/speed_mps",
        "plan/accel_mps2",
        "plan/is_work",
        # Layer 2a: 20 Hz Offboard reference
        "ref/east_m",
        "ref/north_m",
        "ref/ve_mps",
        "ref/vn_mps",
        "ref/speed_mps",
        "ref/ae_mps2",
        "ref/an_mps2",
        "ref/accel_mps2",
        # Layer 2b: PX4 ULog trajectory_setpoint
        "sp/east_m",
        "sp/north_m",
        "sp/alt_m",
        "sp/ve_mps",
        "sp/vn_mps",
        "sp/speed_mps",
        # Layer 3: PX4 EKF state & attitude
        "ekf/east_m",
        "ekf/north_m",
        "ekf/alt_m",
        "ekf/ve_mps",
        "ekf/vn_mps",
        "ekf/vz_mps",
        "ekf/speed_mps",
        "ekf/ae_mps2",
        "ekf/an_mps2",
        "ekf/accel_mps2",
        "ekf/roll_deg",
        "ekf/pitch_deg",
        "ekf/yaw_deg",
        "ekf/tilt_deg",
        "ekf/motor_mean",
        "ekf/battery_v",
        # Layer 4: Gazebo ground truth
        "gt/east_m",
        "gt/north_m",
        "gt/alt_m",
        "gt/ve_mps",
        "gt/vn_mps",
        "gt/speed_mps",
        "gt/tilt_deg",
        # Tracking & localization errors (cm)
        "err/ekf_de_cm",
        "err/ekf_dn_cm",
        "err/ekf_xy_cm",
        "err/gt_de_cm",
        "err/gt_dn_cm",
        "err/gt_xy_cm",
        "err/ekf_minus_gt_de_cm",
        "err/ekf_minus_gt_dn_cm",
        "err/ekf_minus_gt_xy_cm",
        # Flight state & phase flags
        "phase/state_code",
        "phase/phase_code",
        "phase/is_work",
        "phase/is_transit",
        "phase/is_settle",
        "phase/waypoint_idx",
        # Drop events
        "drop/fire_flag",
        "drop/miss_flag",
        "drop/count_cum",
        "drop/target_id",
        "drop/target_east_m",
        "drop/target_north_m",
        "drop/trigger_tilt_deg",
        "drop/pred_err_cm",
        "drop/gt_impact_err_cm",
    ]

    with out_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(headers)
        for i in range(n_rows):
            writer.writerow([
                f"{time_s[i]:.4f}",
                f"{t_grid[i]:.4f}",
                f"{max(0.0, motion_t[i]):.4f}",
                fmt_val(plan_data["east_m"][i], 4),
                fmt_val(plan_data["north_m"][i], 4),
                fmt_val(plan_data["ve_mps"][i], 4),
                fmt_val(plan_data["vn_mps"][i], 4),
                fmt_val(plan_data["speed_mps"][i], 4),
                fmt_val(plan_data["accel_mps2"][i], 4),
                f"{int(plan_data['is_work'][i])}",
                f"{ref_e_g[i]:.4f}",
                f"{ref_n_g[i]:.4f}",
                f"{ref_ve_g[i]:.4f}",
                f"{ref_vn_g[i]:.4f}",
                f"{ref_spd_g[i]:.4f}",
                f"{ref_ae_g[i]:.4f}",
                f"{ref_an_g[i]:.4f}",
                f"{ref_acc_g[i]:.4f}",
                fmt_val(sp_e_g[i], 4),
                fmt_val(sp_n_g[i], 4),
                fmt_val(sp_alt_g[i], 4),
                fmt_val(sp_ve_g[i], 4),
                fmt_val(sp_vn_g[i], 4),
                fmt_val(sp_spd_g[i], 4),
                f"{ekf_e_g[i]:.4f}",
                f"{ekf_n_g[i]:.4f}",
                f"{ekf_alt_g[i]:.4f}",
                f"{ekf_ve_g[i]:.4f}",
                f"{ekf_vn_g[i]:.4f}",
                f"{ekf_vz_g[i]:.4f}",
                f"{ekf_spd_g[i]:.4f}",
                f"{ekf_ae_g[i]:.4f}",
                f"{ekf_an_g[i]:.4f}",
                f"{ekf_acc_g[i]:.4f}",
                f"{ekf_roll_g[i]:.3f}",
                f"{ekf_pitch_g[i]:.3f}",
                f"{ekf_yaw_g[i]:.3f}",
                f"{ekf_tilt_g[i]:.3f}",
                fmt_val(ekf_mot_g[i], 4),
                fmt_val(ekf_bat_g[i], 3),
                fmt_val(gt_e_g[i], 4),
                fmt_val(gt_n_g[i], 4),
                fmt_val(gt_alt_g[i], 4),
                fmt_val(gt_ve_g[i], 4),
                fmt_val(gt_vn_g[i], 4),
                fmt_val(gt_spd_g[i], 4),
                fmt_val(gt_tilt_g[i], 3),
                f"{err_ekf_de[i]:.3f}",
                f"{err_ekf_dn[i]:.3f}",
                f"{err_ekf_xy[i]:.3f}",
                fmt_val(err_gt_de[i], 3),
                fmt_val(err_gt_dn[i], 3),
                fmt_val(err_gt_xy[i], 3),
                fmt_val(err_drift_de[i], 3),
                fmt_val(err_drift_dn[i], 3),
                fmt_val(err_drift_xy[i], 3),
                f"{int(state_g[i])}",
                f"{int(phase_g[i])}",
                f"{int(is_work_g[i])}",
                f"{int(is_transit_g[i])}",
                f"{int(is_settle_g[i])}",
                f"{int(wp_g[i])}",
                f"{int(drop_fire[i])}",
                f"{int(drop_miss[i])}",
                f"{int(drop_cum[i])}",
                fmt_val(drop_tid[i], 0),
                fmt_val(drop_te[i], 4),
                fmt_val(drop_tn[i], 4),
                fmt_val(drop_tilt[i], 3),
                fmt_val(drop_pred_err[i], 2),
                fmt_val(drop_gt_err[i], 2),
            ])

    print(f"Exported PlotJuggler CSV: {out_csv}")
    print(f"  Rows / Rate       : {n_rows} rows @ {rate_hz:.1f} Hz (duration {time_s[-1] - time_s[0]:.2f} s)")
    print(f"  Clock Alignment   : dt_align={dt_align:.4f} s (East match RMSE={align_rmse_m * 100:.2f} cm)")
    print(f"  Field Offset (EKF): offset_e={offset_e:+.4f} m, offset_n={offset_n:+.4f} m (residual E={res_e_cm:.2f} cm, N={res_n_cm:.2f} cm)")
    print(f"  Ground Truth      : {'YES' if has_gt else 'NO (real flight)'} (gt_offset=({gt_off_e:+.3f}, {gt_off_n:+.3f}) m)")
    print(f"  Plan Profile      : {dyn['profile']} (gap={dyn['gap']} m, vw={dyn['vw']}, aw={dyn['aw']}, at={dyn['at']}, alat={dyn['alat']})")
    print(f"  Drop Events       : FIRE={n_fire}, MISSED={n_miss}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path, help="实验运行目录（例如 experiments/mission_02/runs/z1_5620_s1_opt2b）")
    parser.add_argument(
        "--out",
        type=Path,
        default=None,
        help="输出 CSV 路径（默认 <run_dir>/analysis/<experiment_id>_plotjuggler.csv）",
    )
    parser.add_argument("--rate-hz", type=float, default=50.0, help="重采样统一频率 Hz（默认 50 Hz）")
    args = parser.parse_args()

    run_dir = args.run_dir.resolve()
    out_csv = args.out or (run_dir / "analysis" / f"{run_dir.name}_plotjuggler.csv")
    export_run(run_dir, out_csv, args.rate_hz)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
