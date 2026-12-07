"""Check the timed setpoints and one-shot release decisions."""

import math

from agri_replant_bridge.mission_control import (
    DropScheduler, MissionWaypoint, RouteFollower, build_flyby_route,
)
import pytest


def _route():
    return [
        MissionWaypoint(0, "DEPOT", "depot", -1, -0.8, 0.0, 2.0),
        MissionWaypoint(1, "R1_A", "service", 1, 0.0, 0.0, 2.0),
        MissionWaypoint(2, "R1_B", "service", 1, 0.1, 0.0, 2.0),
        MissionWaypoint(3, "R1_C", "service", 1, 0.2, 0.0, 2.0),
        MissionWaypoint(4, "DEPOT", "depot", -1, -0.8, 0.0, 2.0),
    ]


def test_route_setpoints_are_continuous_and_all_dense_targets_fire_once():
    route = build_flyby_route(_route(), 0.1, -0.8, 1.0)
    follower = RouteFollower(route, 0.3, 1.0, 0.5, 1.0, 2.0, 1.0, 0.5)
    scheduler = DropScheduler(route, 0, 0, 0.07, 0.25, 0.45, 10)
    previous = follower.sample()
    fired = []
    t = 0.0
    for _ in range(2000):
        sample = follower.advance(0.05)
        t += 0.05
        assert math.hypot(sample.east - previous.east,
                          sample.north - previous.north) <= 0.050001
        assert math.hypot(sample.ve - previous.ve,
                          sample.vn - previous.vn) / 0.05 <= 1.05
        assert math.hypot(sample.ae - previous.ae,
                          sample.an - previous.an) / 0.05 <= 2.1
        if sample.phase == "WORK":
            assert math.hypot(sample.ve, sample.vn) <= 0.300001
        fired.extend(scheduler.evaluate(
            t, sample.east, sample.north, 2.0,
            sample.ve, sample.vn, 0.0,
            route[sample.target_index].row_id if sample.phase == "WORK" else None,
            sample.complete))
        previous = sample
        if sample.complete:
            break
    assert sample.complete
    assert [(event.kind, event.waypoint.target_id) for event in fired] == [
        ("FIRE", 1), ("FIRE", 2), ("FIRE", 3)]
    assert scheduler.evaluate(t + 1, 0.2, 0, 2, 0, 0, 0, None, True) == []
    assert all(abs(vertex_distance - leg.length) > 1.0e-7
               for leg in follower.legs for index, vertex_distance in leg.vertices
               if route[index].kind == "service")


def test_release_occurs_before_the_aircraft_reaches_the_target():
    route = _route()
    scheduler = DropScheduler(route, 0.1, 0, 0.02, 0.2, 0.5, 10)
    fall_time = math.sqrt(4.0 / 9.80665)
    trigger_x = -0.3 * (fall_time + 0.1)
    events = scheduler.evaluate(1.0, trigger_x, 0, 2, 0.3, 0, 0, 1)
    assert len(events) == 1
    assert events[0].kind == "FIRE"
    assert events[0].waypoint.target_id == 1
    assert abs(events[0].predicted_east) < 1.0e-9
    assert math.isclose(events[0].release_east, trigger_x + 0.03)
    assert events[0].release_east < 0


def test_unstable_attitude_marks_target_missed_without_duplicate_fire():
    scheduler = DropScheduler(_route(), 0, 0, 0.03, 0.2, 0.5, 10)
    lead = 0.3 * math.sqrt(4.0 / 9.80665)
    assert scheduler.evaluate(1.0, -lead, 0, 2, 0.3, 0, 15, 1) == []
    events = scheduler.evaluate(1.1, -lead + 0.1, 0, 2, 0.3, 0, 15, 1)
    assert [(event.kind, event.waypoint.target_id) for event in events] == [
        ("MISSED", 1)]
    assert all(event.waypoint.target_id != 1 for event in
               scheduler.evaluate(1.2, 0.0, 0, 2, 0.3, 0, 0, 1))


def test_next_row_is_not_missed_while_previous_row_is_active():
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -0.8, 0.0, 2.0),
        MissionWaypoint(1, "R1_A", "service", 1, 0.0, 0.2, 2.0),
        MissionWaypoint(2, "R2_A", "service", 2, 0.1, 0.4, 2.0),
        MissionWaypoint(3, "DEPOT", "depot", -1, -0.8, 0.0, 2.0),
    ]
    route = build_flyby_route(raw, 0.1, -0.8, 1.0)
    follower = RouteFollower(route, 0.3, 2.0, 0.5, 2.0, 2.0, 1.0, 0.5, 4.0)
    scheduler = DropScheduler(route, 0, 0, 0.04, 0.25, 0.45, 10)
    events = []
    now_s = 0.0
    while not follower.sample().complete:
        sample = follower.sample()
        row = route[sample.target_index].row_id if sample.phase == "WORK" else None
        events.extend(scheduler.evaluate(
            now_s, sample.east, sample.north, sample.up,
            sample.ve, sample.vn, 0.0, row))
        follower.advance(0.05)
        now_s += 0.05
    assert [(event.kind, event.waypoint.target_id) for event in events] == [
        ("FIRE", 1), ("FIRE", 2)]


def test_cpp_order_is_preserved_during_flyby_conversion():
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -0.8, 0.0, 2.0),
        MissionWaypoint(1, "R2_B", "service", 2, 0.7, 0.4, 2.0),
        MissionWaypoint(2, "R2_A", "service", 2, 0.3, 0.4, 2.0),
        MissionWaypoint(3, "R1_A", "service", 1, 0.2, 0.2, 2.0),
        MissionWaypoint(4, "DEPOT", "depot", -1, -0.8, 0.0, 2.0),
    ]
    route = build_flyby_route(raw, 0.1, -0.8, 1.0, preserve_order=True)
    assert [point.node_id for point in route if point.kind == "service"] == [
        "R2_B", "R2_A", "R1_A"]


def test_north_south_row_uses_north_for_lead_in_and_out():
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -1.0, -1.0, 2.0),
        MissionWaypoint(1, "N1", "service", 3, 2.0, 5.0, 2.0),
        MissionWaypoint(2, "N2", "service", 3, 2.0, 4.0, 2.0),
        MissionWaypoint(3, "DEPOT", "depot", -1, -1.0, -1.0, 2.0),
    ]
    route = build_flyby_route(raw, 0.1, 0.0, 10.0,
                              preserve_order=True, row_axis="north")
    assert [point.node_id for point in route if point.kind == "service"] == [
        "N1", "N2"]
    assert (route[1].east, route[1].north) == (2.0, 5.1)
    assert (route[-2].east, route[-2].north) == (2.0, 3.9)


def test_sparse_gap_becomes_transit_without_losing_drop_targets():
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -0.8, 0.0, 2.0),
        MissionWaypoint(1, "A", "service", 1, 0.0, 0.0, 2.0),
        MissionWaypoint(2, "B", "service", 1, 0.1, 0.0, 2.0),
        MissionWaypoint(3, "C", "service", 1, 1.0, 0.0, 2.0),
        MissionWaypoint(4, "D", "service", 1, 1.1, 0.0, 2.0),
        MissionWaypoint(5, "DEPOT", "depot", -1, -0.8, 0.0, 2.0),
    ]
    route = build_flyby_route(raw, 0.1, -0.8, 2.0,
                              preserve_order=True, work_gap_threshold=0.3)
    assert len([point for point in route if point.kind == "transit"]) == 1
    assert [point.node_id for point in route if point.kind == "service"] == [
        "A", "B", "C", "D"]
    follower = RouteFollower(route, 0.3, 2.0, 0.5, 2.0, 2.0, 1.0, 0.5, 4.0)
    assert any(leg.phase == "TRANSIT" and leg.length > 0.5
               for leg in follower.legs)
    scheduler = DropScheduler(route, 0, 0, 0.07, 0.25, 0.45, 10)
    events = []
    now_s = 0.0
    for _ in range(3000):
        sample = follower.sample()
        row = route[sample.target_index].row_id if sample.phase == "WORK" else None
        events.extend(scheduler.evaluate(
            now_s, sample.east, sample.north, sample.up,
            sample.ve, sample.vn, 0.0, row, sample.complete))
        if sample.complete:
            break
        follower.advance(0.05)
        now_s += 0.05
    assert sample.complete
    assert [(event.kind, event.waypoint.node_id) for event in events] == [
        ("FIRE", "A"), ("FIRE", "B"), ("FIRE", "C"), ("FIRE", "D")]


def test_gently_curved_paddy_row_stays_continuous_and_fires_every_target():
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -2.5, 0.0, 2.0),
        MissionWaypoint(1, "C1_1", "service", 1, 0.20, 0.000, 2.0),
        MissionWaypoint(2, "C1_2", "service", 1, 0.42, 0.025, 2.0),
        MissionWaypoint(3, "C1_3", "service", 1, 0.65, 0.060, 2.0),
        MissionWaypoint(4, "C1_4", "service", 1, 0.88, 0.085, 2.0),
        MissionWaypoint(5, "C1_5", "service", 1, 1.12, 0.095, 2.0),
        # Second curved row traversed in reverse direction (east -> west)
        MissionWaypoint(6, "C2_1", "service", 2, 1.10, 0.420, 2.0),
        MissionWaypoint(7, "C2_2", "service", 2, 0.85, 0.390, 2.0),
        MissionWaypoint(8, "C2_3", "service", 2, 0.60, 0.350, 2.0),
        MissionWaypoint(9, "DEPOT", "depot", -1, -2.5, 0.0, 2.0),
    ]
    route = build_flyby_route(
        raw, 0.1, -2.5, 2.0, preserve_order=True, row_axis="east",
        work_gap_threshold=0.5, max_row_lateral_span=0.5)
    follower = RouteFollower(route, 0.3, 2.0, 0.5, 2.0, 2.0, 1.0, 0.5, 4.0)
    work_legs = [leg for leg in follower.legs if leg.phase == "WORK"]
    assert len(work_legs) == 2
    assert all(leg.curved and leg.spline is not None for leg in work_legs)
    assert all(abs(vertex_distance - leg.length) > 1.0e-7
               for leg in work_legs for index, vertex_distance in leg.vertices
               if route[index].kind == "service")

    scheduler = DropScheduler(route, 0, 0, 0.04, 0.25, 0.45, 10)
    previous = follower.sample()
    events = []
    now_s = 0.0
    for _ in range(4000):
        sample = follower.sample()
        if sample.phase == "WORK":
            assert math.hypot(sample.ve, sample.vn) <= 0.300001
            assert math.hypot(sample.ae, sample.an) <= 0.500001
            if previous.phase == "WORK":
                assert math.hypot(sample.ae - previous.ae,
                                  sample.an - previous.an) / 0.05 <= 2.15
        row = route[sample.target_index].row_id if sample.phase == "WORK" else None
        events.extend(scheduler.evaluate(
            now_s, sample.east, sample.north, sample.up,
            sample.ve, sample.vn, 0.0, row, sample.complete))
        previous = sample
        if sample.complete:
            break
        follower.advance(0.05)
        now_s += 0.05
    assert sample.complete
    assert [(event.kind, event.waypoint.node_id) for event in events] == [
        ("FIRE", "C1_1"), ("FIRE", "C1_2"), ("FIRE", "C1_3"),
        ("FIRE", "C1_4"), ("FIRE", "C1_5"),
        ("FIRE", "C2_1"), ("FIRE", "C2_2"), ("FIRE", "C2_3"),
    ]


def test_curved_north_row_and_excessive_lateral_span_rejection():
    north_raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -1.0, -1.0, 2.0),
        MissionWaypoint(1, "N1", "service", 3, 2.00, 1.0, 2.0),
        MissionWaypoint(2, "N2", "service", 3, 2.04, 1.3, 2.0),
        MissionWaypoint(3, "N3", "service", 3, 2.10, 1.6, 2.0),
        MissionWaypoint(4, "DEPOT", "depot", -1, -1.0, -1.0, 2.0),
    ]
    route = build_flyby_route(
        north_raw, 0.1, -1.0, 3.0, preserve_order=True, row_axis="north",
        work_gap_threshold=0.5)
    follower = RouteFollower(route, 0.3, 2.0, 0.5, 2.0, 2.0, 1.0, 0.5, 4.0)
    work_legs = [leg for leg in follower.legs if leg.phase == "WORK"]
    assert len(work_legs) == 1
    assert work_legs[0].curved

    bad_raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -1.0, 0.0, 2.0),
        MissionWaypoint(1, "BAD1", "service", 1, 0.5, 0.0, 2.0),
        MissionWaypoint(2, "BAD2", "service", 1, 1.0, 0.8, 2.0),
        MissionWaypoint(3, "DEPOT", "depot", -1, -1.0, 0.0, 2.0),
    ]
    with pytest.raises(ValueError, match="lateral span"):
        build_flyby_route(
            bad_raw, 0.1, -1.0, 2.0, preserve_order=True,
            max_row_lateral_span=0.5)


def test_adjacent_30cm_row_mixup_is_rejected_while_long_gradual_bow_passes():
    # Total span is only 0.30 m (< 0.50 m), but a 30 cm cross-row jump over
    # 0.21 m plant spacing violates local slope (1.43 > 0.50).
    adjacent_row_mixup = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -1.0, 0.0, 2.0),
        MissionWaypoint(1, "R5_1", "service", 5, 1.00, 0.00, 2.0),
        MissionWaypoint(2, "R6_MISLABELED", "service", 5, 1.21, 0.30, 2.0),
        MissionWaypoint(3, "R5_3", "service", 5, 1.42, 0.00, 2.0),
        MissionWaypoint(4, "DEPOT", "depot", -1, -1.0, 0.0, 2.0),
    ]
    with pytest.raises(ValueError, match="local slope"):
        build_flyby_route(
            adjacent_row_mixup, 0.1, -1.0, 3.0, preserve_order=True,
            work_gap_threshold=0.5, max_row_lateral_span=0.5,
            max_row_local_slope=0.5, max_work_step_lateral_jump=0.15)

    # Slope is 0.20 / 0.45 = 0.44 (< 0.50) and span is 0.20 m (< 0.50 m),
    # yet jumping 20 cm inside one continuous work segment exceeds half
    # the 30 cm row spacing (0.15 m).
    work_step_jump = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -1.0, 0.0, 2.0),
        MissionWaypoint(1, "W1", "service", 5, 1.00, 0.00, 2.0),
        MissionWaypoint(2, "W2", "service", 5, 1.45, 0.20, 2.0),
        MissionWaypoint(3, "DEPOT", "depot", -1, -1.0, 0.0, 2.0),
    ]
    with pytest.raises(ValueError, match="lateral jump"):
        build_flyby_route(
            work_step_jump, 0.1, -1.0, 3.0, preserve_order=True,
            work_gap_threshold=0.5, max_row_lateral_span=0.5,
            max_row_local_slope=0.5, max_work_step_lateral_jump=0.15)

    # Real long-distance gradual curvature (18 cm across a 10 m gap) passes
    # cleanly because slope is tiny (0.018) and work-step jump is 3 cm.
    gradual_real_row = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -1.0, 0.0, 2.0),
        MissionWaypoint(1, "G1", "service", 5, 1.00, 0.00, 2.0),
        MissionWaypoint(2, "G2", "service", 5, 1.21, 0.03, 2.0),
        MissionWaypoint(3, "G3", "service", 5, 11.21, 0.21, 2.0),
        MissionWaypoint(4, "G4", "service", 5, 11.42, 0.24, 2.0),
        MissionWaypoint(5, "DEPOT", "depot", -1, -1.0, 0.0, 2.0),
    ]
    execution = build_flyby_route(
        gradual_real_row, 0.1, -1.0, 13.0, preserve_order=True,
        work_gap_threshold=0.5, max_row_lateral_span=0.5,
        max_row_local_slope=0.5, max_work_step_lateral_jump=0.15)
    assert [pt.node_id for pt in execution if pt.kind == "service"] == [
        "G1", "G2", "G3", "G4"]
