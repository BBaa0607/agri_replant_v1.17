"""Deterministic anisotropic point- and segment-level DBSCAN."""

from __future__ import annotations

import math
from collections.abc import Sequence

from ..core import PipelineConfig, Point, Segment


def _expand(
    neighbors: list[list[int]], weights: Sequence[int], min_samples: int
) -> list[int]:
    labels = [-2] * len(neighbors)  # -2 unvisited, -1 noise
    cluster_id = 0
    for index in range(len(neighbors)):
        if labels[index] != -2:
            continue
        if sum(weights[item] for item in neighbors[index]) < min_samples:
            labels[index] = -1
            continue
        labels[index] = cluster_id
        queue = list(neighbors[index])
        queued = set(queue)
        while queue:
            current = queue.pop(0)
            if labels[current] == -1:
                labels[current] = cluster_id
            if labels[current] != -2:
                continue
            labels[current] = cluster_id
            if sum(weights[item] for item in neighbors[current]) >= min_samples:
                for item in neighbors[current]:
                    if item not in queued:
                        queue.append(item)
                        queued.add(item)
        cluster_id += 1
    return labels


def _prune_small_clusters(
    labels: list[int], weights: Sequence[int], min_cluster_points: int
) -> list[int]:
    sizes: dict[int, int] = {}
    for index, label in enumerate(labels):
        if label >= 0:
            sizes[label] = sizes.get(label, 0) + weights[index]
    return [
        label
        if label < 0 or sizes.get(label, 0) >= min_cluster_points
        else -1
        for label in labels
    ]


def _point_clusters(
    points: Sequence[Point], config: PipelineConfig
) -> tuple[dict[str, int], int]:
    ordered = tuple(sorted(points, key=lambda item: item.node_id))
    neighbors = [
        [
            index
            for index, second in enumerate(ordered)
            if ((first.x_m - second.x_m) / config.eps_parallel_m) ** 2
            + ((first.y_m - second.y_m) / config.eps_perpendicular_m) ** 2
            <= 1.0
        ]
        for first in ordered
    ]
    labels = _expand(neighbors, [1] * len(ordered), config.min_samples)
    labels = _prune_small_clusters(
        labels, [1] * len(ordered), config.min_cluster_points
    )
    return (
        {point.node_id: label for point, label in zip(ordered, labels)},
        len({label for label in labels if label >= 0}),
    )


def _segment_distance(
    first: Segment, second: Segment, config: PipelineConfig
) -> float:
    first_min, first_max = first.points[0].x_m, first.points[-1].x_m
    second_min, second_max = second.points[0].x_m, second.points[-1].x_m
    if first_max < second_min:
        dx = second_min - first_max
    elif second_max < first_min:
        dx = first_min - second_max
    else:
        dx = 0.0
    dy = abs(first.center_y_m - second.center_y_m)
    return math.hypot(
        dx / config.eps_parallel_m,
        dy / config.eps_perpendicular_m,
    )


def assign_clusters(
    points: Sequence[Point],
    segments: Sequence[Segment],
    config: PipelineConfig,
) -> tuple[dict[str, int], str, int]:
    """Return a cluster label per point using the configured DBSCAN variant."""
    method = config.cluster_method.upper()
    if method == "P_DBSCAN":
        labels, count = _point_clusters(points, config)
        return labels, method, count

    ordered = tuple(sorted(segments, key=lambda item: item.segment_id))
    neighbors = [
        [
            index
            for index, other in enumerate(ordered)
            if _segment_distance(segment, other, config) <= 1.0 + 1e-12
        ]
        for segment in ordered
    ]
    weights = [len(segment.points) for segment in ordered]
    labels = _expand(neighbors, weights, config.min_samples)
    labels = _prune_small_clusters(labels, weights, config.min_cluster_points)
    segment_labels = {
        segment.segment_id: label for segment, label in zip(ordered, labels)
    }
    point_labels = {
        point.node_id: segment_labels.get(segment.segment_id, -1)
        for segment in segments
        for point in segment.points
    }
    return point_labels, method, len({label for label in labels if label >= 0})
