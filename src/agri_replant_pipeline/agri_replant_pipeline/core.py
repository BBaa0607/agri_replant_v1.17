"""Deterministic missing-point selection and closed multi-sortie planning.

The module deliberately contains no ROS imports.  It is the reusable algorithm
layer used by the command-line runner and by ``mission_pipeline_node``.
Intermediate CSV files are written so every final waypoint can be traced back
to an input point, row, cluster and task.
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, Mapping, Sequence


@dataclass(frozen=True)
class Point:
    node_id: str
    scenario_id: str
    seed: int
    x_m: float
    y_m: float
    row_id: int
    plant_id: int
    local_missing_rate: float
    distance_to_depot_m: float
    is_far_sparse_candidate: bool = False
    row_id_verified: bool = True
    validation_flag: str = "ok"


@dataclass(frozen=True)
class PipelineConfig:
    length_m: float = 30.0
    width_m: float = 15.0
    row_spacing_m: float = 0.2
    plant_spacing_m: float = 0.1
    depot_x_m: float = -0.4
    depot_y_m: float = 0.0
    tau_gap_m: float = 0.3
    max_segment_span_m: float = 2.0
    max_bridge_healthy_holes: int = 3
    eps_parallel_m: float = 0.5
    eps_perpendicular_m: float = 0.4
    min_samples: int = 5
    min_cluster_points: int = 2
    min_coverage: float = 0.95
    far_distance_quantile: float = 0.75
    cruise_speed_mps: float = 5.0
    segment_speed_mps: float = 1.0
    turn_time_s: float = 2.0
    service_time_per_point_s: float = 3.0
    takeoff_landing_time_s: float = 20.0
    cross_row_time_s: float = 1.0
    max_sortie_distance_m: float = 3780.0
    max_sortie_time_s: float = 540.0
    max_points_per_sortie: int = 300
    return_reserve_s: float = 60.0
    max_task_points: int = 100
    cluster_method: str = "S_DBSCAN"

    def __post_init__(self) -> None:
        positive_values = {
            "length_m": self.length_m,
            "width_m": self.width_m,
            "row_spacing_m": self.row_spacing_m,
            "plant_spacing_m": self.plant_spacing_m,
            "tau_gap_m": self.tau_gap_m,
            "max_segment_span_m": self.max_segment_span_m,
            "eps_parallel_m": self.eps_parallel_m,
            "eps_perpendicular_m": self.eps_perpendicular_m,
            "min_samples": self.min_samples,
            "min_cluster_points": self.min_cluster_points,
            "cruise_speed_mps": self.cruise_speed_mps,
            "segment_speed_mps": self.segment_speed_mps,
            "max_sortie_distance_m": self.max_sortie_distance_m,
            "max_sortie_time_s": self.max_sortie_time_s,
            "max_points_per_sortie": self.max_points_per_sortie,
            "max_task_points": self.max_task_points,
        }
        for name, value in positive_values.items():
            if value <= 0:
                raise ValueError(f"{name} must be positive")
        if not 0.0 < self.min_coverage <= 1.0:
            raise ValueError("min_coverage must be in (0, 1]")
        if not 0.0 <= self.far_distance_quantile <= 1.0:
            raise ValueError("far_distance_quantile must be in [0, 1]")
        if self.max_bridge_healthy_holes < 0:
            raise ValueError("max_bridge_healthy_holes must be non-negative")
        if self.max_sortie_time_s <= self.return_reserve_s:
            raise ValueError("max_sortie_time_s must exceed return_reserve_s")
        if self.cluster_method.upper() not in {"P_DBSCAN", "S_DBSCAN"}:
            raise ValueError("cluster_method must be P_DBSCAN or S_DBSCAN")


@dataclass(frozen=True)
class Segment:
    segment_id: str
    row_id: int
    points: tuple[Point, ...]
    bridged_healthy_holes: int

    @property
    def point_ids(self) -> tuple[str, ...]:
        return tuple(point.node_id for point in self.points)

    @property
    def center_x_m(self) -> float:
        return sum(point.x_m for point in self.points) / len(self.points)

    @property
    def center_y_m(self) -> float:
        return sum(point.y_m for point in self.points) / len(self.points)

    @property
    def span_m(self) -> float:
        return self.points[-1].x_m - self.points[0].x_m

    @property
    def gaps_m(self) -> tuple[float, ...]:
        return tuple(b.x_m - a.x_m for a, b in zip(self.points, self.points[1:]))


@dataclass(frozen=True)
class State:
    task_id: str
    state_id: str
    points: tuple[Point, ...]

    @property
    def internal_distance_m(self) -> float:
        return sum(_distance(a, b) for a, b in zip(self.points, self.points[1:]))

    @property
    def turn_count(self) -> int:
        return sum(a.row_id != b.row_id for a, b in zip(self.points, self.points[1:]))


@dataclass(frozen=True)
class Task:
    task_id: str
    kind: str
    cluster_label: int
    points: tuple[Point, ...]
    states: tuple[State, ...]


@dataclass(frozen=True)
class Waypoint:
    node_id: str
    x_m: float
    y_m: float
    row_id: int | None
    kind: str
    task_id: str | None


@dataclass(frozen=True)
class Sortie:
    sortie_id: int
    states: tuple[State, ...]
    waypoints: tuple[Waypoint, ...]


@dataclass(frozen=True)
class PipelineSummary:
    scenario_id: str
    n_raw_points: int
    n_validated_points: int
    n_selected_points: int
    n_excluded_points: int
    achieved_coverage: float
    n_segments: int
    n_clusters: int
    n_macro_tasks: int
    n_sorties: int
    total_distance_m: float
    total_time_s: float
    bridged_healthy_holes: int
    potential_false_drop_rate: float
    feasible: bool
    output_dir: str


def _distance(first: Point | Waypoint, second: Point | Waypoint) -> float:
    return math.hypot(second.x_m - first.x_m, second.y_m - first.y_m)


def _truth(value: object) -> bool:
    return str(value or "").strip().lower() in {"1", "true", "yes", "y"}


def _number(row: Mapping[str, str], key: str, default: float = 0.0) -> float:
    value = row.get(key)
    return default if value in (None, "") else float(value)


def read_points(path: str | Path, config: PipelineConfig) -> tuple[Point, ...]:
    """Read both raw E12 CSV and the validated-point CSV already in the workspace."""
    points: list[Point] = []
    with Path(path).open("r", encoding="utf-8-sig", newline="") as handle:
        for row in csv.DictReader(handle):
            if "is_missing" in row and not _truth(row.get("is_missing")):
                continue
            node_id = str(row.get("node_id") or row.get("point_id") or "").strip()
            if not node_id:
                raise ValueError("input point is missing node_id")
            x_m = float(row["x_m"])
            y_m = float(row["y_m"])
            distance = _number(
                row,
                "distance_to_depot_m",
                math.hypot(x_m - config.depot_x_m, y_m - config.depot_y_m),
            )
            points.append(
                Point(
                    node_id=node_id,
                    scenario_id=str(row.get("scenario_id") or "unknown"),
                    seed=int(float(row.get("seed") or 0)),
                    x_m=x_m,
                    y_m=y_m,
                    row_id=int(float(row.get("row_id") or 0)),
                    plant_id=int(
                        float(row.get("plant_id") or round(x_m / config.plant_spacing_m))
                    ),
                    local_missing_rate=_number(row, "local_missing_rate"),
                    distance_to_depot_m=distance,
                    is_far_sparse_candidate=_truth(row.get("is_far_sparse_candidate")),
                    row_id_verified=(
                        _truth(row.get("row_id_verified"))
                        if "row_id_verified" in row
                        else True
                    ),
                    validation_flag=str(row.get("validation_flag") or "ok"),
                )
            )
    return tuple(points)


def validate_points(points: Iterable[Point], config: PipelineConfig) -> tuple[Point, ...]:
    source = tuple(points)
    ids = [point.node_id for point in source]
    if len(ids) != len(set(ids)):
        raise ValueError("duplicate node_id in input")
    validated: list[Point] = []
    tolerance = config.row_spacing_m * 0.25
    for point in source:
        if not (0.0 <= point.x_m <= config.length_m and 0.0 <= point.y_m <= config.width_m):
            raise ValueError(f"point {point.node_id} is outside field")
        expected_y = point.row_id * config.row_spacing_m
        verified = abs(point.y_m - expected_y) <= tolerance
        validated.append(
            Point(
                **{**asdict(point), "row_id_verified": verified,
                   "validation_flag": "ok" if verified else "row_coordinate_mismatch"}
            )
        )
    return tuple(validated)


# Algorithm stages live in ``algorithms/``; this module only orchestrates them
# and writes artifacts.
def _write_csv(
    path: Path,
    fieldnames: Sequence[str],
    rows: Iterable[Mapping[str, object]],
) -> None:
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(
            handle, fieldnames=list(fieldnames), extrasaction="ignore"
        )
        writer.writeheader()
        writer.writerows(rows)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _json_yaml(path: Path, payload: Mapping[str, object]) -> None:
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def run_pipeline(
    input_path: str | Path,
    output_dir: str | Path,
    config: PipelineConfig | None = None,
    *,
    overwrite: bool = False,
) -> PipelineSummary:
    """Run all offline stages and write a self-contained result directory."""
    # Import stage implementations lazily: the stage modules use the immutable
    # data models declared above, while this module owns orchestration and I/O.
    from .algorithms.clustering import assign_clusters as stage_assign_clusters
    from .algorithms.planning import plan_route as stage_plan_route
    from .algorithms.segmentation import build_segments as stage_build_segments
    from .algorithms.selection import select_points as stage_select_points
    from .algorithms.topology import build_tasks as stage_build_tasks

    cfg = config or PipelineConfig()
    input_file = Path(input_path)
    result_dir = Path(output_dir)
    if result_dir.exists():
        if not overwrite:
            raise FileExistsError(f"result directory already exists: {result_dir}")
        if any(result_dir.iterdir()):
            raise FileExistsError(
                "refusing to overwrite non-empty pipeline result directory"
            )
    raw = read_points(input_file, cfg)
    validated = validate_points(raw, cfg)
    raw_segments = stage_build_segments(validated, cfg)
    labels, method, cluster_count = stage_assign_clusters(validated, raw_segments, cfg)
    selected, excluded, reasons, coverage = stage_select_points(
        validated, raw_segments, labels, cfg
    )
    segments = stage_build_segments(selected, cfg)
    selected_labels = {
        point.node_id: labels.get(point.node_id, -1) for point in selected
    }
    tasks = stage_build_tasks(selected, segments, selected_labels, cfg.max_task_points)
    sorties, total_distance, total_time, feasible = stage_plan_route(tasks, cfg)
    scenario_id = validated[0].scenario_id if validated else "unknown"
    summary = PipelineSummary(
        scenario_id=scenario_id,
        n_raw_points=len(raw),
        n_validated_points=len(validated),
        n_selected_points=len(selected),
        n_excluded_points=len(excluded),
        achieved_coverage=coverage,
        n_segments=len(segments),
        n_clusters=cluster_count,
        n_macro_tasks=len(tasks),
        n_sorties=len(sorties),
        total_distance_m=total_distance,
        total_time_s=total_time,
        bridged_healthy_holes=sum(
            segment.bridged_healthy_holes for segment in segments
        ),
        potential_false_drop_rate=(
            sum(segment.bridged_healthy_holes for segment in segments)
            / max(
                1,
                len(selected)
                + sum(segment.bridged_healthy_holes for segment in segments),
            )
        ),
        feasible=feasible,
        output_dir=str(result_dir),
    )

    result_dir.mkdir(parents=True, exist_ok=True)

    _write_csv(result_dir / "validated_points.csv", [
        "node_id", "scenario_id", "seed", "x_m", "y_m", "row_id", "plant_id",
        "local_missing_rate", "distance_to_depot_m", "row_id_verified", "validation_flag",
    ], (asdict(point) for point in validated))
    _write_csv(
        result_dir / "selection.csv",
        ["node_id", "selected", "reason", "distance_to_depot_m"],
        (
            {
                "node_id": point.node_id,
                "selected": point.node_id not in reasons,
                "reason": reasons.get(point.node_id, "kept"),
                "distance_to_depot_m": point.distance_to_depot_m,
            }
            for point in validated
        ),
    )
    _write_csv(result_dir / "row_segments.csv", [
        "segment_id", "row_id", "point_ids", "start_point_id", "end_point_id", "center_x_m",
        "center_y_m", "span_m", "mean_gap_m", "max_gap_m",
        "bridged_healthy_holes", "service_order",
    ], ({
        "segment_id": segment.segment_id,
        "row_id": segment.row_id,
        "point_ids": ";".join(segment.point_ids),
        "start_point_id": segment.points[0].node_id,
        "end_point_id": segment.points[-1].node_id,
        "center_x_m": segment.center_x_m,
        "center_y_m": segment.center_y_m,
        "span_m": segment.span_m,
        "mean_gap_m": (
            sum(segment.gaps_m) / len(segment.gaps_m)
            if segment.gaps_m
            else 0.0
        ),
        "max_gap_m": max(segment.gaps_m) if segment.gaps_m else 0.0,
        "bridged_healthy_holes": segment.bridged_healthy_holes,
        "service_order": ";".join(segment.point_ids),
    } for segment in segments))
    _write_csv(
        result_dir / "cluster_assignments.csv",
        ["node_id", "cluster_method", "cluster_label", "selected"],
        (
            {
                "node_id": point.node_id,
                "cluster_method": method,
                "cluster_label": labels.get(point.node_id, -1),
                "selected": point.node_id not in reasons,
            }
            for point in validated
        ),
    )
    _write_csv(
        result_dir / "patch_topology.csv",
        [
            "task_id", "kind", "cluster_label", "state_id", "point_ids",
            "entry_point_id", "exit_point_id", "internal_distance_m", "turn_count",
        ],
        (
            {
                "task_id": task.task_id,
                "kind": task.kind,
                "cluster_label": task.cluster_label,
                "state_id": state.state_id,
                "point_ids": ";".join(point.node_id for point in state.points),
                "entry_point_id": state.points[0].node_id,
                "exit_point_id": state.points[-1].node_id,
                "internal_distance_m": state.internal_distance_m,
                "turn_count": state.turn_count,
            }
            for task in tasks
            for state in task.states
        ),
    )
    _write_csv(
        result_dir / "route_waypoints.csv",
        ["sortie_id", "sequence", "node_id", "x_m", "y_m", "row_id", "kind", "task_id"],
        (
            {"sortie_id": sortie.sortie_id, "sequence": index, **asdict(waypoint)}
            for sortie in sorties
            for index, waypoint in enumerate(sortie.waypoints)
        ),
    )
    transition_rows = []
    for sortie in sorties:
        previous_x, previous_y = cfg.depot_x_m, cfg.depot_y_m
        previous_task, previous_row = "DEPOT", ""
        for state in (*sortie.states, None):
            if state is None:
                destination_x, destination_y = cfg.depot_x_m, cfg.depot_y_m
                task_id, row_id = "DEPOT", ""
            else:
                destination_x, destination_y = state.points[0].x_m, state.points[0].y_m
                task_id, row_id = state.task_id, str(state.points[0].row_id)
            distance = math.hypot(destination_x - previous_x, destination_y - previous_y)
            transition_rows.append(
                {
                    "sortie_id": sortie.sortie_id,
                    "from_task_id": previous_task,
                    "to_task_id": task_id,
                    "from_row_id": previous_row,
                    "to_row_id": row_id,
                    "distance_m": distance,
                    "cruise_time_s": distance / cfg.cruise_speed_mps,
                    "cross_row_time_s": (
                        cfg.cross_row_time_s
                        if previous_row and row_id and previous_row != row_id
                        else 0.0
                    ),
                }
            )
            if state is None:
                break
            previous = state.points[-1]
            previous_x, previous_y = previous.x_m, previous.y_m
            previous_task, previous_row = state.task_id, str(previous.row_id)
    _write_csv(result_dir / "transition_edges.csv", [
        "sortie_id", "from_task_id", "to_task_id", "from_row_id", "to_row_id",
        "distance_m", "cruise_time_s", "cross_row_time_s",
    ], transition_rows)
    _write_csv(result_dir / "summary.csv", list(asdict(summary).keys()), [asdict(summary)])
    _json_yaml(result_dir / "config.yaml", asdict(cfg))
    _json_yaml(result_dir / "manifest.yaml", {
        "scenario_id": scenario_id, "input_path": str(input_file.resolve()),
        "input_sha256": _sha256(input_file), "created_at": datetime.now(timezone.utc).isoformat(),
        "pipeline_version": "agri-replant-pipeline-0.1.0", "cluster_method": method,
    })
    (result_dir / "report.md").write_text(
        "# Agri replant pipeline report\n\n" + "\n".join(
            f"- {key}: {value}" for key, value in asdict(summary).items()
        ) + "\n", encoding="utf-8"
    )
    return summary
