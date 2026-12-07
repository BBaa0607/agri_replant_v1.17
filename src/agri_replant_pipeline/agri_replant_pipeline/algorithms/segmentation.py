"""Extract deterministic along-row service segments from missing points."""

from __future__ import annotations

from collections.abc import Iterable

from ..core import PipelineConfig, Point, Segment


def _bridged_holes(points: list[Point]) -> int:
    return sum(
        max(0, second.plant_id - first.plant_id - 1)
        for first, second in zip(points, points[1:])
    )


def _make_segment(row_id: int, index: int, points: list[Point]) -> Segment:
    return Segment(
        segment_id=f"SEG_R{row_id:03d}_{index:04d}",
        row_id=row_id,
        points=tuple(points),
        bridged_healthy_holes=_bridged_holes(points),
    )


def build_segments(
    points: Iterable[Point], config: PipelineConfig
) -> tuple[Segment, ...]:
    """Group points on each crop row under gap/span/healthy-hole limits."""
    rows: dict[int, list[Point]] = {}
    for point in points:
        rows.setdefault(point.row_id, []).append(point)

    segments: list[Segment] = []
    for row_id in sorted(rows):
        ordered = sorted(
            rows[row_id], key=lambda item: (item.x_m, item.plant_id, item.node_id)
        )
        current: list[Point] = []
        segment_index = 0
        for point in ordered:
            if not current:
                current = [point]
                continue
            gap_m = point.x_m - current[-1].x_m
            span_m = point.x_m - current[0].x_m
            candidate = [*current, point]
            if (
                gap_m <= config.tau_gap_m + 1e-12
                and span_m <= config.max_segment_span_m + 1e-12
                and _bridged_holes(candidate) <= config.max_bridge_healthy_holes
            ):
                current.append(point)
                continue
            segments.append(_make_segment(row_id, segment_index, current))
            segment_index += 1
            current = [point]
        if current:
            segments.append(_make_segment(row_id, segment_index, current))
    return tuple(segments)
