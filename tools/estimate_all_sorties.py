#!/usr/bin/env python3
"""Estimate every planned sortie using the current Offboard route profile."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import shutil
import sys
from collections import defaultdict
from pathlib import Path

import yaml


WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORKSPACE / "src" / "agri_replant_bridge"))
from agri_replant_bridge.mission_control import (  # noqa: E402
    MissionWaypoint, RouteFollower, build_flyby_route,
)


FIELDS = (
    "sortie_id", "service_points", "execution_waypoints", "trajectory_legs",
    "work_distance_m", "transit_distance_m", "total_distance_m",
    "constant_work_s", "constant_transit_s", "constant_motion_s",
    "trajectory_work_s", "trajectory_transit_s", "trajectory_motion_s",
    "takeoff_landing_allowance_s", "constant_total_s", "trajectory_total_s",
)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _positive(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("数值必须是有限的正数")
    return number


def _nonnegative(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError("数值必须是有限的非负数")
    return number


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="对全部架次计算匀速估算和当前 Offboard 轨迹估算；不按时间阈值分类")
    parser.add_argument("--run-dir", required=True, type=Path,
                        help="由 create_experiment.py 建立的独立离线实验目录")
    parser.add_argument("--route-file", type=Path, default=(
        WORKSPACE / "experiments/mission_01/baseline/e12/"
        "ubuntu_reproduction/route_waypoints.csv"),
        help="16 架次规划航线源文件；会复制到本次实验的 planning/")
    parser.add_argument("--flight-altitude-m", type=_positive, default=2.0)
    parser.add_argument("--takeoff-landing-s", type=_nonnegative, default=20.0,
                        help="固定起降时间假设，默认采用规划器的 20 s")
    parser.add_argument("--expected-sorties", type=int, default=16)
    return parser.parse_args()


def _load_route(
    path: Path, altitude: float,
) -> dict[int, list[MissionWaypoint]]:
    grouped: dict[int, list[tuple[int, MissionWaypoint]]] = defaultdict(list)
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        required = {"sortie_id", "sequence", "node_id", "x_m", "y_m",
                    "row_id", "kind"}
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            missing = sorted(required - set(reader.fieldnames or []))
            raise ValueError(f"航线缺少必要字段: {missing}")
        for line, record in enumerate(reader, start=2):
            try:
                sortie_id = int(record["sortie_id"])
                sequence = int(record["sequence"])
                east, north = float(record["x_m"]), float(record["y_m"])
                row_id = int(record["row_id"]) if record["row_id"] else -1
                kind = record["kind"].strip().lower()
                if not all(math.isfinite(v) for v in (east, north)):
                    raise ValueError("坐标不是有限数")
                if (sortie_id < 1 or sequence < 0
                        or kind not in ("depot", "service")):
                    raise ValueError("架次、顺序或航点类型无效")
                if kind == "service" and (row_id < 0 or not record["node_id"]):
                    raise ValueError("作业点缺少行号或目标 ID")
                point = MissionWaypoint(sequence, record["node_id"], kind,
                                        row_id, east, north, altitude)
                grouped[sortie_id].append((sequence, point))
            except (TypeError, ValueError) as error:
                raise ValueError(f"{path}:{line}: {error}") from error
    if not grouped:
        raise ValueError("航线文件没有架次")
    routes = {}
    for sortie_id, items in sorted(grouped.items()):
        items.sort(key=lambda item: item[0])
        if [sequence for sequence, _ in items] != list(range(len(items))):
            raise ValueError(f"架次 {sortie_id} 的 sequence 不连续或重复")
        route = [point for _, point in items]
        if (len(route) < 3 or route[0].kind != "depot"
                or route[-1].kind != "depot"):
            raise ValueError(f"架次 {sortie_id} 不是起终点为 DEPOT 的闭合航线")
        if math.hypot(route[0].east - route[-1].east,
                      route[0].north - route[-1].north) > 0.05:
            raise ValueError(f"架次 {sortie_id} 的终点未返回 DEPOT")
        if any(point.kind != "service" for point in route[1:-1]):
            raise ValueError(f"架次 {sortie_id} 有不支持的内部航点")
        routes[sortie_id] = route
    return routes


def _estimate(sortie_id: int, route: list[MissionWaypoint],
              params: dict, allowance_s: float) -> dict:
    if params["flyby_row_reorder"]:
        route = build_flyby_route(
            route, params["work_lead_distance_m"],
            params["field_min_east_m"], params["field_max_east_m"])
    tilt_accel = 9.80665 * math.tan(
        math.radians(params["work_tilt_limit_deg"])) * 0.6
    effective_work_accel = min(params["work_accel_mps2"], tilt_accel)
    follower = RouteFollower(
        route, params["work_speed_mps"], params["transit_speed_mps"],
        effective_work_accel, params["transit_accel_mps2"],
        params["jerk_limit_mps3"], params["approach_distance_m"],
        params["max_tracking_error_m"], params["transit_jerk_limit_mps3"])
    work = [leg for leg in follower.legs if leg.phase in ("WORK", "APPROACH")]
    transit = [leg for leg in follower.legs if leg.phase == "TRANSIT"]
    work_distance = sum(leg.length for leg in work)
    transit_distance = sum(leg.length for leg in transit)
    constant_work = work_distance / params["work_speed_mps"]
    constant_transit = transit_distance / params["transit_speed_mps"]
    trajectory_work = sum(leg.duration for leg in work)
    trajectory_transit = sum(leg.duration for leg in transit)
    return {
        "sortie_id": sortie_id,
        "service_points": sum(point.kind == "service" for point in route),
        "execution_waypoints": len(route),
        "trajectory_legs": len(follower.legs),
        "work_distance_m": work_distance,
        "transit_distance_m": transit_distance,
        "total_distance_m": work_distance + transit_distance,
        "constant_work_s": constant_work,
        "constant_transit_s": constant_transit,
        "constant_motion_s": constant_work + constant_transit,
        "trajectory_work_s": trajectory_work,
        "trajectory_transit_s": trajectory_transit,
        "trajectory_motion_s": trajectory_work + trajectory_transit,
        "takeoff_landing_allowance_s": allowance_s,
        "constant_total_s": constant_work + constant_transit + allowance_s,
        "trajectory_total_s": (
            trajectory_work + trajectory_transit + allowance_s),
    }


def main() -> int:
    args = _parse_args()
    run_dir = args.run_dir.expanduser().resolve()
    route_source = args.route_file.expanduser().resolve()
    config_file = run_dir / "config/offboard_params.yaml"
    planning_file = run_dir / "planning/route_waypoints.csv"
    result_file = run_dir / "analysis/sortie_estimates.csv"
    manifest_file = run_dir / "analysis/estimate_manifest.json"
    if args.expected_sorties < 1:
        raise ValueError("--expected-sorties 必须大于零")
    if (not (run_dir / "experiment.yaml").is_file()
            or not config_file.is_file()):
        raise FileNotFoundError("--run-dir 必须是 create_experiment.py 创建的实验目录")
    if not route_source.is_file():
        raise FileNotFoundError(f"缺少航线文件: {route_source}")
    if result_file.exists() or manifest_file.exists():
        raise FileExistsError("本次离线统计已经存在；请换用新的 run_id，避免覆盖")
    if (planning_file.exists()
            and _sha256(planning_file) != _sha256(route_source)):
        raise FileExistsError("planning/route_waypoints.csv 与指定航线不同，拒绝覆盖")
    params = yaml.safe_load(config_file.read_text(encoding="utf-8"))[
        "agri_replant_offboard"]["ros__parameters"]
    required = (
        "flyby_row_reorder", "work_lead_distance_m", "field_min_east_m",
        "field_max_east_m", "work_speed_mps", "transit_speed_mps",
        "work_accel_mps2", "transit_accel_mps2", "jerk_limit_mps3",
        "transit_jerk_limit_mps3", "approach_distance_m",
        "max_tracking_error_m", "work_tilt_limit_deg",
    )
    if any(key not in params for key in required):
        missing = [key for key in required if key not in params]
        raise ValueError(f"Offboard 参数不完整: {missing}")
    routes = _load_route(route_source, args.flight_altitude_m)
    if sorted(routes) != list(range(1, args.expected_sorties + 1)):
        raise ValueError(
            f"架次编号必须是 1 到 {args.expected_sorties}，实际为 {sorted(routes)}")
    results = [_estimate(sortie_id, route, params, args.takeoff_landing_s)
               for sortie_id, route in sorted(routes.items())]
    if not planning_file.exists():
        shutil.copy2(route_source, planning_file)
    with result_file.open("x", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        for result in results:
            writer.writerow({key: f"{value:.2f}" if isinstance(value, float)
                             else value for key, value in result.items()})
    manifest = {
        "method": "current_offboard_route_follower",
        "route_file": "planning/route_waypoints.csv",
        "route_sha256": _sha256(planning_file),
        "params_file": "config/offboard_params.yaml",
        "params_sha256": _sha256(config_file),
        "flight_altitude_m": args.flight_altitude_m,
        "takeoff_landing_allowance_s": args.takeoff_landing_s,
        "work_phase_includes_approach": True,
        "constant_formula": (
            "work_distance_m/work_speed_mps + "
            "transit_distance_m/transit_speed_mps"),
        "trajectory_formula": "sum(RouteFollower.legs.duration)",
        "threshold_classification": None,
        "result_file": "analysis/sortie_estimates.csv",
    }
    manifest_file.write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    print("架次  作业点  匀速航线(s)  Offboard轨迹(s)  轨迹+起降(s)")
    for result in results:
        print(f"{result['sortie_id']:>4}  {result['service_points']:>4}  "
              f"{result['constant_motion_s']:>11.1f}  "
              f"{result['trajectory_motion_s']:>15.1f}  "
              f"{result['trajectory_total_s']:>12.1f}")
    print(result_file)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
