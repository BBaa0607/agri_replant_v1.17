#!/usr/bin/env python3
"""Extract verified real ULog + ROS + mission_02 field data into JSON for top-journal plotting.

Run from workspace root (uses standard python3 with pyulog + pyyaml):
    python3 docs/opening_proposal/scripts/extract_opening_plot_data.py
"""

from __future__ import annotations

import csv
import json
import math
import statistics
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import yaml
from pyulog import ULog

SCRIPT_DIR = Path(__file__).resolve().parent
WS = SCRIPT_DIR.parents[2]
sys.path.insert(0, str(WS / "src" / "agri_replant_bridge"))
from agri_replant_bridge.mission_control import (  # noqa: E402
    MissionWaypoint,
    RouteFollower,
    build_flyby_route,
)

BASE = WS / "experiments/mission_02/runs"
OUT_JSON = SCRIPT_DIR / "opening_plot_data.json"


def load_csv(p: Path):
    with p.open("r", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def extract_run(rname: str, depot, fmin, fmax, gap, profile, aw, at, jw, jt, alat):
    rdir = BASE / rname
    flight = load_csv(rdir / "execution/offboard_flight.csv")
    drops = load_csv(rdir / "execution/drop_events.csv")
    plan = load_csv(rdir / "planning/route_waypoints.csv")

    s1_plan = [r for r in plan if int(r["sortie_id"]) == 1]
    raw_wps = [
        MissionWaypoint(i, r["node_id"], r["kind"], int(r["row_id"]), float(r["x_m"]), float(r["y_m"]), 2.0)
        for i, r in enumerate(s1_plan)
    ]
    ex_wps = build_flyby_route(raw_wps, 0.1, fmin, fmax, preserve_order=True, work_gap_threshold=gap)
    fol = RouteFollower(
        ex_wps, 0.3, 2.0, aw, at, jw, 1.0, 0.8, jt,
        trajectory_profile=profile, work_lateral_accel_limit=alat,
    )
    pred_wt = sum(leg.duration for leg in fol.legs)

    exec_rows = [r for r in flight if r["state"] == "MISSION"]
    phase_dur, state_dur = Counter(), Counter()
    settle_durs = []
    in_s = False
    cur_s = 0.0
    for a, b in zip(flight, flight[1:]):
        dt = (int(b["timestamp_us"]) - int(a["timestamp_us"])) / 1e6
        if 0 < dt <= 1.0:
            state_dur[a["state"]] += dt
            if a["state"] == "MISSION":
                phase_dur[a["phase"]] += dt
                if a["phase"] == "SETTLE":
                    in_s = True
                    cur_s += dt
                elif in_s:
                    settle_durs.append(cur_s)
                    in_s = False
                    cur_s = 0.0
    if in_s:
        settle_durs.append(cur_s)

    work_rows = [r for r in exec_rows if r["phase"] == "WORK"]
    dn_w = [float(r["north_m"]) - float(r["reference_north_m"]) for r in work_rows]
    de_w = [float(r["east_m"]) - float(r["reference_east_m"]) for r in work_rows]
    fires = [r for r in drops if r["event"] == "FIRE"]
    misses = [r for r in drops if r["event"] == "MISSED"]
    ftilts = [float(r["trigger_tilt_deg"]) for r in fires if r.get("trigger_tilt_deg")]
    tilts = [float(r["tilt_deg"]) for r in exec_rows]

    u = ULog(str(rdir / "px4/flight.ulg"), [
        "vehicle_local_position", "vehicle_local_position_groundtruth", "actuator_motors",
    ])
    get = lambda n: next(d.data for d in u.data_list if d.name == n)
    lp, gt, _ = map(get, ["vehicle_local_position", "vehicle_local_position_groundtruth", "actuator_motors"])

    t_ros = np.array([int(r["timestamp_us"]) * 1e-6 for r in flight])
    e_ros = np.array([float(r["east_m"]) - depot[0] for r in flight])
    t_lp = lp["timestamp"].astype(float) * 1e-6
    e_lp = lp["y"] - lp["y"][0]
    i0 = next(i for i, r in enumerate(flight) if -float(r["down_m"]) > 0.5)
    j0 = int(np.where(-lp["z"] > 0.5)[0][0])
    dt0 = t_ros[i0] - t_lp[j0]
    dt_al = min(
        (float(np.sqrt(np.mean((e_ros - np.interp(t_ros - (dt0 + o), t_lp, e_lp)) ** 2))), dt0 + o)
        for o in np.linspace(-0.5, 0.5, 201)
    )[1]
    t_m0 = int(exec_rows[0]["timestamp_us"]) * 1e-6 - dt_al
    t_m1 = int(exec_rows[-1]["timestamp_us"]) * 1e-6 - dt_al
    t_gt = gt["timestamp"].astype(float) * 1e-6

    m_lp = (t_lp >= t_m0) & (t_lp <= t_m1)
    acc = np.hypot(lp["ax"][m_lp], lp["ay"][m_lp])
    acc_int = float(np.sum((acc[:-1] ** 2) * np.diff(t_lp[m_lp])))
    tot_s = sum(v for k, v in state_dur.items() if k in ("TAKEOFF", "MISSION", "RETURN_TO_DEPOT", "LAND"))

    gt_e = []
    for f in fires:
        tf = int(f["timestamp_us"]) * 1e-6 - dt_al
        ge = float(np.interp(tf, t_gt, gt["y"]))
        gn = float(np.interp(tf, t_gt, gt["x"]))
        gz = float(np.interp(tf, t_gt, -gt["z"]))
        gve = float(np.interp(tf, t_gt, gt["vy"]))
        gvn = float(np.interp(tf, t_gt, gt["vx"]))
        tfl = math.sqrt(2.0 * max(0.0, gz) / 9.80665)
        gt_e.append(math.hypot(
            ge + gve * tfl - float(f["target_east_m"]),
            gn + gvn * tfl - float(f["target_north_m"]),
        ) * 100.0)

    return {
        "run": rname,
        "fire": len(fires),
        "total_targets": len(fires) + len(misses),
        "tot_s": round(tot_s, 2),
        "work_s": round(phase_dur["WORK"], 2),
        "transit_s": round(phase_dur["TRANSIT"], 2),
        "settle_s": round(phase_dur["SETTLE"], 2),
        "pred_wt_s": round(pred_wt, 2),
        "real_wt_s": round(phase_dur["WORK"] + phase_dur["TRANSIT"], 2),
        "settle_count": len(settle_durs),
        "settle_timeouts": sum(1 for d in settle_durs if d >= 3.90),
        "settle_mean_s": round(statistics.mean(settle_durs), 3),
        "dn_rmse_cm": round(math.sqrt(sum(x * x for x in dn_w) / len(dn_w)) * 100, 2),
        "de_rmse_cm": round(math.sqrt(sum(x * x for x in de_w) / len(de_w)) * 100, 2),
        "tilt_p95": round(float(np.percentile(tilts, 95)), 2),
        "tilt_max": round(float(max(tilts)), 2),
        "acc_p95": round(float(np.percentile(acc, 95)), 2),
        "acc_max": round(float(np.max(acc)), 2),
        "energy_total": round(acc_int, 2),
        "energy_per_pt": round(acc_int / max(1, len(fires)), 3),
        "fire_tilts": [round(x, 3) for x in ftilts],
        "gt_impact_cm": [round(x, 2) for x in gt_e],
        "dt_al": dt_al,
    }


def extract_r18_curve_trace(rname: str, depot):
    """Extract exact ref, EKF, and GT trajectory across Z2 Row 18 sharp bend."""
    rdir = BASE / rname
    flight = load_csv(rdir / "execution/offboard_flight.csv")
    route = load_csv(rdir / "execution/execution_route.csv")
    drops = load_csv(rdir / "execution/drop_events.csv")
    u = ULog(str(rdir / "px4/flight.ulg"), ["vehicle_local_position", "vehicle_local_position_groundtruth"])
    lp = next(d.data for d in u.data_list if d.name == "vehicle_local_position")
    gt = next(d.data for d in u.data_list if d.name == "vehicle_local_position_groundtruth")
    t_ros = np.array([int(r["timestamp_us"]) * 1e-6 for r in flight])
    e_ros = np.array([float(r["east_m"]) - depot[0] for r in flight])
    t_lp = lp["timestamp"].astype(float) * 1e-6
    e_lp = lp["y"] - lp["y"][0]
    t_gt = gt["timestamp"].astype(float) * 1e-6
    i0 = next(i for i, r in enumerate(flight) if -float(r["down_m"]) > 0.5)
    j0 = int(np.where(-lp["z"] > 0.5)[0][0])
    dt0 = t_ros[i0] - t_lp[j0]
    dt_al = min(
        (float(np.sqrt(np.mean((e_ros - np.interp(t_ros - (dt0 + o), t_lp, e_lp)) ** 2))), dt0 + o)
        for o in np.linspace(-0.5, 0.5, 201)
    )[1]

    pts_ref, pts_ekf, pts_gt, ts, v_mag, tilts = [], [], [], [], [], []
    t_start = None
    for r in flight:
        if r["state"] == "MISSION" and r["phase"] == "WORK":
            re, rn = float(r["reference_east_m"]), float(r["reference_north_m"])
            if 5.40 <= re <= 7.35 and 3.70 <= rn <= 4.05:
                t = int(r["timestamp_us"]) * 1e-6
                if t_start is None:
                    t_start = t
                tu = t - dt_al
                ge = float(np.interp(tu, t_gt, gt["y"]))
                gn = float(np.interp(tu, t_gt, gt["x"]))
                ts.append(round(t - t_start, 3))
                pts_ref.append([round(re, 4), round(rn, 4)])
                pts_ekf.append([round(float(r["east_m"]), 4), round(float(r["north_m"]), 4)])
                pts_gt.append([round(ge, 4), round(gn, 4)])
                v_mag.append(round(math.hypot(float(r["ve_mps"]), float(r["vn_mps"])), 4))
                tilts.append(round(float(r["tilt_deg"]), 3))

    targets = []
    for r in route:
        if r["kind"] == "service" and int(r["row_id"]) == 18:
            e, n = float(r["east_m"]), float(r["north_m"])
            if 5.40 <= e <= 7.35:
                ev = next(
                    (d["event"] for d in drops if d["node_id"] == r["node_id"] and d["event"] in ("FIRE", "MISSED")),
                    "",
                )
                targets.append({"id": r["node_id"], "e": round(e, 4), "n": round(n, 4), "event": ev})
    return {
        "run": rname, "t": ts, "ref": pts_ref, "ekf": pts_ekf, "gt": pts_gt,
        "v": v_mag, "tilt": tilts, "targets": targets,
    }


def extract_field_overview():
    """Extract mission_02 world config and zone point summaries."""
    wcfg = yaml.safe_load((WS / "src/agri_replant_sim/config/mission02_world.yaml").open(encoding="utf-8"))
    zones_out = {}
    depots = {
        "Z1": (-3.5, 7.0), "Z2": (-4.5, 4.5), "Z3": (10.0, -5.5),
        "Z4": (-30.5, 15.5), "Z5": (24.5, 8.0),
    }
    for z in ("Z1", "Z2", "Z3", "Z4", "Z5"):
        pts = load_csv(WS / f"experiments/mission_02/zones/{z}/missing_points.csv")
        xs = [float(p["x_m"]) for p in pts]
        ys = [float(p["y_m"]) for p in pts]
        zones_out[z] = {
            "count": len(pts),
            "depot_local": list(depots[z]),
            "x_range": [round(min(xs), 2), round(max(xs), 2)],
            "y_range": [round(min(ys), 2), round(max(ys), 2)],
            "sample_pts": [[round(float(p["x_m"]), 2), round(float(p["y_m"]), 2)] for p in pts],
        }
    return {"world_cfg": wcfg, "zones": zones_out}


def main() -> None:
    data = {
        "ablation_z2": [
            extract_run("z2_5620_s1_run01", (-4.5, 4.5), -4.5, 20.5, 0.50, "quintic", 0.35, 1.0, 1.0, 1.5, 0.0),
            extract_run("z2_5620_s1_opt1",  (-4.5, 4.5), -4.5, 20.5, 1.18, "quintic", 0.35, 1.0, 1.0, 1.5, 0.0),
            extract_run("z2_5620_s1_opt2",  (-4.5, 4.5), -4.5, 20.5, 1.74, "scurve7", 0.35, 1.0, 1.0, 1.5, 0.0),
            extract_run("z2_5620_s1_opt2b", (-4.5, 4.5), -4.5, 20.5, 1.74, "scurve7", 0.20, 0.70, 0.50, 0.80, 0.025),
        ],
        "ablation_z1": [
            extract_run("z1_5620_s1_run01", (-3.5, 7.0), -3.5, 20.5, 0.50, "quintic", 0.35, 1.0, 1.0, 1.5, 0.0),
            extract_run("z1_5620_s1_opt1",  (-3.5, 7.0), -3.5, 20.5, 1.18, "quintic", 0.35, 1.0, 1.0, 1.5, 0.0),
            extract_run("z1_5620_s1_opt2",  (-3.5, 7.0), -3.5, 20.5, 1.74, "scurve7", 0.35, 1.0, 1.0, 1.5, 0.0),
            extract_run("z1_5620_s1_opt2b", (-3.5, 7.0), -3.5, 20.5, 1.74, "scurve7", 0.20, 0.70, 0.50, 0.80, 0.025),
        ],
        "five_zones_opt2b": [
            extract_run("z1_5620_s1_opt2b", (-3.5, 7.0),  -3.5, 20.5, 1.74, "scurve7", 0.20, 0.70, 0.50, 0.80, 0.025),
            extract_run("z2_5620_s1_opt2b", (-4.5, 4.5),  -4.5, 20.5, 1.74, "scurve7", 0.20, 0.70, 0.50, 0.80, 0.025),
            extract_run("z3_5620_s1_opt2b", (10.0, -5.5), -0.5, 20.5, 1.74, "scurve7", 0.20, 0.70, 0.50, 0.80, 0.025),
            extract_run("z4_5620_s1_opt2b", (-30.5, 15.5), -30.5, 20.5, 1.74, "scurve7", 0.20, 0.70, 0.50, 0.80, 0.025),
            extract_run("z5_5620_s1_opt2b", (24.5, 8.0),  -0.5, 24.5, 1.74, "scurve7", 0.20, 0.70, 0.50, 0.80, 0.025),
        ],
        "r18_curve_opt2": extract_r18_curve_trace("z2_5620_s1_opt2", (-4.5, 4.5)),
        "r18_curve_opt2b": extract_r18_curve_trace("z2_5620_s1_opt2b", (-4.5, 4.5)),
        "field": extract_field_overview(),
        "global_5zone_planner": {
            "labels": ["基线\n(run01)", "阶段一\n(opt1)", "阶段二初版\n(opt2)", "阶段二终版\n(opt2b)"],
            "sorties": [32, 30, 23, 26],
            "violations": [12, 0, 0, 0],
            "total_time_min": [215.4, 200.7, 147.4, 171.7],
            "stops": [1352, 904, 714, 714],
            "zone_sorties_old": [4, 11, 3, 6, 8],
            "zone_sorties_opt2b": [3, 9, 2, 5, 7],
        },
    }
    OUT_JSON.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    print(f"Wrote {OUT_JSON} ({OUT_JSON.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()
