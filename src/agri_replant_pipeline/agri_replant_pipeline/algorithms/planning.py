"""Nearest-entry closed multi-sortie route planning under flight constraints."""

from __future__ import annotations

import math
from collections.abc import Sequence

from ..core import PipelineConfig, Sortie, State, Task, Waypoint


def _distance_xy(first: Waypoint | object, second: object) -> float:
    return math.hypot(second.x_m - first.x_m, second.y_m - first.y_m)


def _waypoints(states: Sequence[State], config: PipelineConfig) -> tuple[Waypoint, ...]:
    depot = Waypoint("DEPOT", config.depot_x_m, config.depot_y_m, None, "depot", None)
    service = tuple(
        Waypoint(point.node_id, point.x_m, point.y_m, point.row_id, "service", state.task_id)
        for state in states
        for point in state.points
    )
    return depot, *service, depot


def _sortie(sortie_id: int, states: Sequence[State], config: PipelineConfig) -> Sortie:
    return Sortie(sortie_id, tuple(states), _waypoints(states, config))


def _best_state(task: Task, x_m: float, y_m: float) -> State:
    return min(
        task.states,
        key=lambda state: (
            math.hypot(state.points[0].x_m - x_m, state.points[0].y_m - y_m),
            state.state_id,
        ),
    )


def _cost(sortie: Sortie, config: PipelineConfig) -> tuple[float, float]:
    transition = 0.0
    previous_x, previous_y = config.depot_x_m, config.depot_y_m
    previous_row: int | None = None
    cross_rows = 0
    for state in sortie.states:
        entry = state.points[0]
        transition += math.hypot(entry.x_m - previous_x, entry.y_m - previous_y)
        if previous_row is not None and previous_row != entry.row_id:
            cross_rows += 1
        previous = state.points[-1]
        previous_x, previous_y, previous_row = previous.x_m, previous.y_m, previous.row_id
    transition += math.hypot(previous_x - config.depot_x_m, previous_y - config.depot_y_m)
    internal = sum(state.internal_distance_m for state in sortie.states)
    turns = sum(state.turn_count for state in sortie.states)
    count = sum(len(state.points) for state in sortie.states)
    distance = transition + internal
    time_s = (
        transition / config.cruise_speed_mps
        + internal / config.segment_speed_mps
        + turns * config.turn_time_s
        + count * config.service_time_per_point_s
        + cross_rows * config.cross_row_time_s
        + config.takeoff_landing_time_s
    )
    return distance, time_s


def _feasible(sortie: Sortie, config: PipelineConfig) -> bool:
    distance, time_s = _cost(sortie, config)
    count = sum(len(state.points) for state in sortie.states)
    return (
        distance <= config.max_sortie_distance_m + 1e-9
        and time_s + config.return_reserve_s <= config.max_sortie_time_s + 1e-9
        and count <= config.max_points_per_sortie
    )


def plan_route(
    tasks: Sequence[Task], config: PipelineConfig
) -> tuple[tuple[Sortie, ...], float, float, bool]:
    """Order tasks greedily by nearest feasible entry and split into sorties."""
    remaining = {task.task_id: task for task in tasks}
    ordered: list[Task] = []
    current_x, current_y = config.depot_x_m, config.depot_y_m
    while remaining:
        task, state = min(
            (
                (task, _best_state(task, current_x, current_y))
                for task in remaining.values()
            ),
            key=lambda item: (
                math.hypot(item[1].points[0].x_m - current_x, item[1].points[0].y_m - current_y),
                item[0].task_id,
            ),
        )
        ordered.append(task)
        current_x, current_y = state.points[-1].x_m, state.points[-1].y_m
        del remaining[task.task_id]

    sorties: list[Sortie] = []
    current_states: list[State] = []
    current_x, current_y = config.depot_x_m, config.depot_y_m
    for task in ordered:
        choice = _best_state(task, current_x, current_y)
        candidate = _sortie(len(sorties) + 1, [*current_states, choice], config)
        if not _feasible(candidate, config):
            if not current_states:
                raise ValueError(f"task {choice.task_id} cannot fit a closed sortie")
            sorties.append(_sortie(len(sorties) + 1, current_states, config))
            choice = _best_state(task, config.depot_x_m, config.depot_y_m)
            current_states = [choice]
            if not _feasible(_sortie(len(sorties) + 1, current_states, config), config):
                raise ValueError(f"task {choice.task_id} cannot fit a closed sortie")
        else:
            current_states.append(choice)
        current_x, current_y = choice.points[-1].x_m, choice.points[-1].y_m
    if current_states:
        sorties.append(_sortie(len(sorties) + 1, current_states, config))
    costs = [_cost(sortie, config) for sortie in sorties]
    return (
        tuple(sorties),
        sum(item[0] for item in costs),
        sum(item[1] for item in costs),
        all(_feasible(item, config) for item in sorties),
    )
