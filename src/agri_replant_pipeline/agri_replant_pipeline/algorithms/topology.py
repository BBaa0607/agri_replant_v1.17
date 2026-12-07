"""Convert clustered points and row segments into routeable macro tasks."""

from __future__ import annotations

from collections import defaultdict
from collections.abc import Mapping, Sequence

from ..core import Point, Segment, State, Task


def _states(task_id: str, points: Sequence[Point]) -> tuple[State, ...]:
    candidates: list[tuple[Point, ...]] = []
    for reverse_rows, reverse_x in (
        (False, False),
        (True, True),
        (False, True),
        (True, False),
    ):
        rows: dict[int, list[Point]] = defaultdict(list)
        for point in points:
            rows[point.row_id].append(point)
        ordered: list[Point] = []
        for row_id in sorted(rows, reverse=reverse_rows):
            ordered.extend(
                sorted(
                    rows[row_id],
                    key=lambda item: (item.x_m, item.node_id),
                    reverse=reverse_x,
                )
            )
        candidate = tuple(ordered)
        if candidate not in candidates:
            candidates.append(candidate)
    if len(candidates) == 1:
        candidates.append(candidates[0])
    return tuple(
        State(task_id, f"{task_id}_STATE_{index}", candidate)
        for index, candidate in enumerate(candidates)
    )


def build_tasks(
    points: Sequence[Point],
    segments: Sequence[Segment],
    labels: Mapping[str, int],
    max_task_points: int,
) -> tuple[Task, ...]:
    """Create patch, segment and isolated tasks with entry/exit states."""
    if max_task_points <= 0:
        raise ValueError("max_task_points must be positive")
    point_by_id = {point.node_id: point for point in points}
    groups: dict[int, list[Point]] = defaultdict(list)
    for point in points:
        label = labels.get(point.node_id, -1)
        if label >= 0:
            groups[label].append(point)

    tasks: list[Task] = []
    claimed: set[str] = set()
    for label in sorted(groups):
        ordered = sorted(groups[label], key=lambda item: (item.row_id, item.x_m, item.node_id))
        for part, start in enumerate(range(0, len(ordered), max_task_points), start=1):
            chunk = tuple(ordered[start:start + max_task_points])
            task_id = f"PATCH_{label:04d}_PART_{part:03d}"
            tasks.append(Task(task_id, "patch", label, chunk, _states(task_id, chunk)))
            claimed.update(point.node_id for point in chunk)

    for segment in sorted(segments, key=lambda item: item.segment_id):
        remaining = tuple(
            point
            for point in segment.points
            if point.node_id in point_by_id and point.node_id not in claimed
        )
        if remaining:
            task_id = f"SEGMENT_{segment.segment_id}"
            tasks.append(Task(task_id, "segment", -1, remaining, _states(task_id, remaining)))
            claimed.update(point.node_id for point in remaining)

    for point in sorted(points, key=lambda item: item.node_id):
        if point.node_id not in claimed:
            task_id = f"POINT_{point.node_id}"
            tasks.append(Task(task_id, "isolated", -1, (point,), _states(task_id, (point,))))
    return tuple(tasks)
