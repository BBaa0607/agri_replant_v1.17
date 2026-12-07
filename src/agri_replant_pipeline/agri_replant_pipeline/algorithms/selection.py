"""Select service points while enforcing the configured coverage floor."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence

from ..core import PipelineConfig, Point, Segment


def select_points(
    points: Sequence[Point],
    segments: Sequence[Segment],
    labels: Mapping[str, int],
    config: PipelineConfig,
) -> tuple[tuple[Point, ...], tuple[Point, ...], dict[str, str], float]:
    """Drop only far, isolated cluster-noise points up to the coverage budget."""
    if not points:
        return (), (), {}, 1.0
    segment_by_point = {
        point.node_id: segment for segment in segments for point in segment.points
    }
    distances = sorted(point.distance_to_depot_m for point in points)
    quantile_index = min(
        len(distances) - 1,
        max(0, math.ceil(config.far_distance_quantile * (len(points) - 1))),
    )
    threshold = distances[quantile_index]
    eligible = [
        point
        for point in points
        if labels.get(point.node_id, -1) == -1
        and len(segment_by_point[point.node_id].points) == 1
        and point.distance_to_depot_m >= threshold
    ]
    max_exclusions = math.floor((1.0 - config.min_coverage) * len(points))
    excluded = tuple(
        sorted(
            eligible,
            key=lambda item: (-item.distance_to_depot_m, item.node_id),
        )[:max_exclusions]
    )
    excluded_ids = {point.node_id for point in excluded}
    selected = tuple(point for point in points if point.node_id not in excluded_ids)
    reasons = {point.node_id: "far_singleton_noise" for point in excluded}
    return selected, excluded, reasons, len(selected) / len(points)
