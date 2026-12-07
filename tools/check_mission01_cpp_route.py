#!/usr/bin/env python3
"""Read-only preflight for the C++ mission_01 route and Offboard route builder."""

from __future__ import annotations

import argparse
import csv
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import yaml


WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORKSPACE / "src" / "agri_replant_bridge"))
from agri_replant_bridge.mission_control import (  # noqa: E402
    DropScheduler, MissionWaypoint, RouteFollower, build_flyby_route,
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--route-file", required=True, type=Path)
    parser.add_argument("--input-file", type=Path, default=(
        WORKSPACE / "experiments/mission_01/input/missing_points.csv"))
    parser.add_argument("--params-file", type=Path, default=(
        WORKSPACE / "src/agri_replant_bridge/config/offboard_params.yaml"))
    parser.add_argument("--max-motion-s", type=float, default=460.0)
    parser.add_argument("--min-coverage", type=float, default=0.95)
    args = parser.parse_args()

    with args.input_file.open(newline="", encoding="utf-8-sig") as stream:
        expected = Counter(row["node_id"] for row in csv.DictReader(stream))
    if not expected or any(count != 1 for count in expected.values()):
        raise ValueError("输入靶点为空或 node_id 重复")

    selection_path = args.route_file.parent / "selection.csv"
    selected: Counter[str] = Counter()
    excluded: Counter[str] = Counter()
    with selection_path.open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            if row["selected"] == "True" and row["reason"] == "kept":
                selected[row["node_id"]] += 1
            elif (row["selected"] == "False" and
                  row["reason"] == "far_singleton_noise"):
                excluded[row["node_id"]] += 1
            else:
                raise ValueError(f"筛选状态无效: {row['node_id']}")
    if selected + excluded != expected or sum(selected.values()) / sum(
            expected.values()) + 1.0e-12 < args.min_coverage:
        raise ValueError("筛选记录不完整或低于覆盖率下限")

    with args.params_file.open(encoding="utf-8") as stream:
        params = yaml.safe_load(stream)["agri_replant_offboard"]["ros__parameters"]

    groups: dict[int, list[MissionWaypoint]] = defaultdict(list)
    observed: Counter[str] = Counter()
    with args.route_file.open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            point = MissionWaypoint(
                int(row["sequence"]), row["node_id"], row["kind"],
                int(row["row_id"]), float(row["x_m"]), float(row["y_m"]), 2.0)
            groups[int(row["sortie_id"])].append(point)
            if point.kind == "service":
                observed[point.node_id] += 1
    if observed != selected:
        missing = sum((selected - observed).values())
        extra = sum((observed - selected).values())
        raise ValueError(f"靶点未守恒：缺少 {missing}，多出/重复 {extra}")
    if sorted(groups) != list(range(1, len(groups) + 1)):
        raise ValueError("架次编号不连续")

    durations = []
    ideal_fires = 0
    for sortie_id, route in sorted(groups.items()):
        if [point.target_id for point in route] != list(range(len(route))):
            raise ValueError(f"架次 {sortie_id} 的 sequence 不连续")
        if len(route) < 3 or route[0].kind != "depot" or route[-1].kind != "depot":
            raise ValueError(f"架次 {sortie_id} 不是 depot 闭环")
        if any(point.kind != "service" for point in route[1:-1]):
            raise ValueError(f"架次 {sortie_id} 含非作业内部点")
        if math.hypot(route[0].east - route[-1].east,
                      route[0].north - route[-1].north) > 1.0e-6:
            raise ValueError(f"架次 {sortie_id} 未返回起飞点")
        execution = build_flyby_route(
            route, params["work_lead_distance_m"], -0.4, 30.0,
            preserve_order=True, row_axis="east",
            work_gap_threshold=params["work_gap_threshold_m"])
        if [point.node_id for point in execution if point.kind == "service"] != [
            point.node_id for point in route[1:-1]
        ]:
            raise ValueError(f"架次 {sortie_id} 的 C++ 靶点顺序被执行端改写")
        follower = RouteFollower(
            execution, params["work_speed_mps"], params["transit_speed_mps"],
            params["work_accel_mps2"], params["transit_accel_mps2"],
            params["jerk_limit_mps3"], params["approach_distance_m"],
            params["max_tracking_error_m"], params["transit_jerk_limit_mps3"])
        durations.append(sum(leg.duration for leg in follower.legs))
        service_indices = {index for index, point in enumerate(execution)
                           if point.kind == "service"}
        inside_work = {
            index for leg in follower.legs if leg.phase == "WORK"
            for index, distance in leg.vertices
            if distance < leg.length - 1.0e-7
        }
        if service_indices != inside_work:
            raise ValueError(f"架次 {sortie_id} 存在不在作业段内部的靶点")

        scheduler = DropScheduler(
            execution, params["release_delay_s"],
            params["outlet_below_vehicle_m"], params["impact_tolerance_m"],
            params["minimum_release_interval_s"],
            params["maximum_release_speed_mps"], params["work_tilt_limit_deg"],
            params["drop_offset_east_m"], params["drop_offset_north_m"])
        decisions = []
        now_s = 0.0
        step_s = 1.0 / params["control_rate_hz"]
        max_steps = math.ceil(durations[-1] / step_s) + len(follower.legs) + 100
        for _ in range(max_steps):
            sample = follower.sample()
            active_row = (execution[sample.target_index].row_id
                          if sample.phase == "WORK" else None)
            decisions.extend(scheduler.evaluate(
                now_s, sample.east, sample.north, sample.up,
                sample.ve, sample.vn, 0.0, active_row, sample.complete))
            if sample.complete:
                break
            follower.advance(step_s)
            now_s += step_s
        if not sample.complete or any(item.kind != "FIRE" for item in decisions):
            raise ValueError(f"架次 {sortie_id} 理想跟踪投放预检未通过")
        if Counter(item.waypoint.node_id for item in decisions) != Counter(
                point.node_id for point in execution if point.kind == "service"):
            raise ValueError(f"架次 {sortie_id} 理想跟踪投放靶点不守恒")
        ideal_fires += len(decisions)

    maximum = max(durations)
    print(f"mission_01 C++ route: {len(groups)} sorties, "
          f"{sum(observed.values())}/{sum(expected.values())} retained targets, "
          f"max Offboard motion {maximum:.1f} s, "
          f"limit {args.max_motion_s:.1f} s")
    if maximum > args.max_motion_s:
        raise ValueError(f"有 {sum(t > args.max_motion_s for t in durations)} "
                         "架次超过执行时长上限")
    print(f"PASS: CSV -> ordered flyby -> timed trajectory -> "
          f"ideal-tracking drops {ideal_fires}/{sum(selected.values())}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, KeyError, TypeError, ValueError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        raise SystemExit(1) from error
