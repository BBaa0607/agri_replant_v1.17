"""Check the timed setpoints and one-shot release decisions."""

import math

from agri_replant_bridge.mission_control import (
    DropScheduler, MissionWaypoint, RouteFollower, WorkEntrySettlingGate,
    build_flyby_route, scurve7_duration,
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


def test_route_follower_stops_at_work_entry_boundary_and_settling_gate_holds():
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -2.0, 0.0, 2.0),
        MissionWaypoint(1, "R1_A", "service", 1, 1.0, 1.5, 2.0),
        MissionWaypoint(2, "DEPOT", "depot", -1, -2.0, 0.0, 2.0),
    ]
    route = build_flyby_route(
        raw, 0.1, -2.0, 2.0, preserve_order=True, work_gap_threshold=0.5)
    follower = RouteFollower(route, 0.3, 2.0, 0.5, 2.0, 2.0, 1.0, 0.5, 4.0)
    assert follower.legs[0].phase == "TRANSIT"
    assert follower.legs[1].phase == "WORK"

    # Advance across the TRANSIT->WORK boundary with stop_before_work=True.
    for _ in range(500):
        sample = follower.advance(0.05, stop_before_work=True)
        if follower.leg_index == 1:
            break
    assert follower.leg_index == 1
    assert follower.leg_time == 0.0
    assert sample.phase == "WORK"
    assert math.isclose(sample.east, 0.9, abs_tol=1e-9)
    assert math.isclose(sample.north, 1.5, abs_tol=1e-9)
    assert sample.ve == 0.0 and sample.vn == 0.0

    # Gate rejects tilted apex (even when speed momentarily crosses zero) and
    # only releases after pos/vel/tilt stay within tolerance for hold_duration_s.
    gate = WorkEntrySettlingGate(
        enabled=True,
        position_tolerance_m=0.03,
        speed_tolerance_mps=0.05,
        tilt_tolerance_deg=2.5,
        hold_duration_s=0.20,
        timeout_s=2.0,
    )
    gate.begin(10.0, sample, follower.leg_index)
    assert gate.active
    hold = gate.hold_sample()
    assert hold.phase == "SETTLE"
    assert hold.ve == 0.0 and hold.vn == 0.0

    # Apex: small speed (0.02), small pos error (0.02), but still tilted 4.3 deg!
    assert gate.update(10.05, 0.92, 1.50, 0.01, -0.02, 4.3) is None
    assert gate.active
    # Rebound: tilt drops below 2.5 deg, but speed spikes to 0.12 m/s!
    assert gate.update(10.15, 0.91, 1.48, 0.00, -0.12, 1.5) is None
    assert gate.active
    # Converged, but hold window resets on a brief perturbation before 0.20 s.
    assert gate.update(10.30, 0.91, 1.51, 0.01, -0.01, 1.0) is None
    assert gate.update(10.40, 0.91, 1.51, 0.01, -0.01, 1.0) is None
    assert gate.update(10.45, 0.94, 1.51, 0.01, -0.01, 1.0) is None  # pos=0.04>0.03
    assert gate.active
    # Continuous steady window [10.50 .. 10.70] releases cleanly.
    assert gate.update(10.50, 0.905, 1.505, 0.01, -0.01, 0.8) is None
    assert gate.update(10.60, 0.905, 1.502, 0.01, -0.01, 0.8) is None
    assert gate.update(10.70, 0.903, 1.501, 0.01, 0.00, 0.7) == "settled"
    assert not gate.active
    assert gate.settled_count == 1
    assert gate.timeout_count == 0
    assert math.isclose(gate.total_dwell_s, 0.70, abs_tol=1e-6)


def test_settling_gate_timeout_prevents_deadlock_under_sustained_disturbance():
    sample = RouteFollower(
        [
            MissionWaypoint(0, "DEPOT", "depot", -1, 0.0, 0.0, 2.0),
            MissionWaypoint(1, "END", "depot", -1, 1.0, 0.0, 2.0),
        ],
        0.3, 2.0, 0.5, 2.0, 2.0, 1.0, 0.5, 4.0,
    ).sample()
    gate = WorkEntrySettlingGate(
        enabled=True,
        position_tolerance_m=0.03,
        speed_tolerance_mps=0.05,
        tilt_tolerance_deg=2.5,
        hold_duration_s=0.20,
        timeout_s=1.5,
    )
    gate.begin(20.0, sample, 1)
    assert gate.update(21.0, 0.08, 0.05, 0.01, 0.01, 4.0) is None
    assert gate.active
    assert gate.update(21.5, 0.08, 0.05, 0.01, 0.01, 4.0) == "timeout"
    assert not gate.active
    assert gate.timeout_count == 1
    assert gate.settled_count == 0
    assert math.isclose(gate.total_dwell_s, 1.5, abs_tol=1e-6)


def test_anisotropic_settling_gate_tolerates_along_row_lag_but_blocks_cross_row_error():
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -2.0, 0.0, 2.0),
        MissionWaypoint(1, "R1_A", "service", 1, 1.0, 1.5, 2.0),
        MissionWaypoint(2, "DEPOT", "depot", -1, -2.0, 0.0, 2.0),
    ]
    route = build_flyby_route(
        raw, 0.1, -2.0, 2.0, preserve_order=True, work_gap_threshold=0.5)
    follower = RouteFollower(route, 0.3, 2.0, 0.5, 2.0, 2.0, 1.0, 0.5, 4.0)
    for _ in range(500):
        sample = follower.advance(0.05, stop_before_work=True)
        if follower.leg_index == 1:
            break
    tangent = follower.leg_entry_tangent(follower.leg_index)
    assert math.isclose(tangent[0], 1.0, abs_tol=1e-9)
    assert math.isclose(tangent[1], 0.0, abs_tol=1e-9)

    gate = WorkEntrySettlingGate(
        enabled=True,
        position_tolerance_m=0.025,
        speed_tolerance_mps=0.04,
        tilt_tolerance_deg=2.5,
        hold_duration_s=0.20,
        timeout_s=2.5,
        along_position_tolerance_m=0.10,
        along_speed_tolerance_mps=0.12,
    )
    gate.begin(30.0, sample, follower.leg_index, direction_enu=tangent)
    assert gate.anisotropic

    # Cross-track error (3.5 cm > 2.5 cm) must keep gate closed even with tiny along error.
    assert gate.update(30.05, 0.90, 1.535, 0.02, 0.01, 0.5) is None
    assert gate.active
    # Cross-track velocity (0.06 m/s > 0.04 m/s) must also keep gate closed.
    assert gate.update(30.10, 0.90, 1.51, 0.02, 0.06, 0.5) is None
    assert gate.active
    # Excessive along-track overshoot (11 cm > 10 cm lead-in) must keep gate closed.
    assert gate.update(30.15, 1.01, 1.51, 0.02, 0.01, 0.5) is None
    assert gate.active
    # Harmless along-row offset (7 cm <= 10 cm) + along-row drift (0.09 m/s <= 0.12 m/s)
    # with clean cross-track (1.2 cm, 0.01 m/s) and level tilt (0.6 deg) must settle!
    assert gate.update(30.20, 0.97, 1.512, 0.09, 0.01, 0.6) is None
    assert gate.update(30.30, 0.97, 1.510, 0.08, 0.01, 0.5) is None
    assert gate.update(30.40, 0.97, 1.508, 0.07, 0.01, 0.4) == "settled"
    assert not gate.active
    assert gate.settled_count == 1
    assert math.isclose(gate.last_along_error_m, 0.07, abs_tol=1e-6)
    assert math.isclose(gate.last_cross_error_m, 0.008, abs_tol=1e-6)

    # Also verify North-axis row (rotated 90 deg) swaps along/cross properly.
    north_raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -1.0, -1.0, 2.0),
        MissionWaypoint(1, "N1", "service", 2, 2.0, 1.0, 2.0),
        MissionWaypoint(2, "DEPOT", "depot", -1, -1.0, -1.0, 2.0),
    ]
    north_route = build_flyby_route(
        north_raw, 0.1, -1.0, 2.0, preserve_order=True, row_axis="north",
        work_gap_threshold=0.5)
    nf = RouteFollower(north_route, 0.3, 2.0, 0.5, 2.0, 2.0, 1.0, 0.5, 4.0)
    for _ in range(500):
        ns = nf.advance(0.05, stop_before_work=True)
        if nf.leg_index == 1:
            break
    nt = nf.leg_entry_tangent(nf.leg_index)
    assert math.isclose(nt[0], 0.0, abs_tol=1e-9)
    assert math.isclose(nt[1], 1.0, abs_tol=1e-9)
    gate.begin(40.0, ns, nf.leg_index, direction_enu=nt)
    # 7 cm along North (ns.north + 0.07), 1 cm cross East (ns.east + 0.01) -> settles!
    assert gate.update(40.0, ns.east + 0.01, ns.north + 0.07, 0.01, 0.08, 0.5) is None
    assert gate.update(40.2, ns.east + 0.01, ns.north + 0.07, 0.01, 0.08, 0.5) == "settled"
    assert not gate.active


def test_scurve7_straight_and_curved_bounds_with_zero_accel_cruise():
    # Verify all 4 S-curve duration regimes against analytical closed forms
    # 1) Long cruise (10m WORK, gz_5620): v=0.3, a=0.35, j=1.0 -> T_ramp=1.20714s, T=34.5405s
    assert math.isclose(scurve7_duration(10.0, 0.3, 0.35, 1.0),
                        10.0 / 0.3 + 0.3 / 0.35 + 0.35 / 1.0, rel_tol=1e-6)
    # 2) Long cruise (20m TRANSIT, gz_5620): v=2.0, a=1.0, j=1.5 -> T=12.6667s
    assert math.isclose(scurve7_duration(20.0, 2.0, 1.0, 1.5),
                        20.0 / 2.0 + 2.0 / 1.0 + 1.0 / 1.5, rel_tol=1e-6)
    # 3) Short double-triangular jerk (0.05m): L = 2*j*tj^3 -> T = 4*(L/(2j))^(1/3)
    assert math.isclose(scurve7_duration(0.05, 0.3, 0.35, 1.0),
                        4.0 * ((0.05 / 2.0) ** (1.0 / 3.0)), rel_tol=1e-6)
    # 4) Triangular accel + cruise (v*j < a^2): v=0.2, a=1.0, j=1.0 -> tj=sqrt(0.2)
    assert math.isclose(scurve7_duration(2.0, 0.2, 1.0, 1.0),
                        2.0 / 0.2 + 2.0 * math.sqrt(0.2), rel_tol=1e-6)

    # Full curved-row + straight-row gz_5620 simulation under scurve7:
    # must strictly honor v/a/j limits, achieve exact a=0 steady cruise on long
    # work segments, beat quintic duration decisively, and fire 100% of targets.
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -3.5, 0.0, 2.0),
        MissionWaypoint(1, "S1", "service", 1, 0.20, 0.000, 2.0),
        MissionWaypoint(2, "S2", "service", 1, 1.50, 0.030, 2.0),
        MissionWaypoint(3, "S3", "service", 1, 2.80, 0.065, 2.0),
        MissionWaypoint(4, "S4", "service", 1, 4.10, 0.080, 2.0),
        MissionWaypoint(5, "S5", "service", 1, 5.40, 0.085, 2.0),
        MissionWaypoint(6, "R2_1", "service", 2, 5.40, 0.600, 2.0),
        MissionWaypoint(7, "R2_2", "service", 2, 3.80, 0.600, 2.0),
        MissionWaypoint(8, "R2_3", "service", 2, 2.20, 0.600, 2.0),
        MissionWaypoint(9, "R2_4", "service", 2, 0.60, 0.600, 2.0),
        MissionWaypoint(10, "DEPOT", "depot", -1, -3.5, 0.0, 2.0),
    ]
    route = build_flyby_route(
        raw, 0.1, -3.5, 8.0, preserve_order=True, row_axis="east",
        work_gap_threshold=1.74, max_row_lateral_span=0.5)
    f_quintic = RouteFollower(
        route, 0.3, 2.0, 0.35, 1.0, 1.0, 1.0, 0.8, 1.5,
        trajectory_profile="quintic")
    f_scurve = RouteFollower(
        route, 0.3, 2.0, 0.35, 1.0, 1.0, 1.0, 0.8, 1.5,
        trajectory_profile="scurve7")
    dur_q = sum(leg.duration for leg in f_quintic.legs)
    dur_s = sum(leg.duration for leg in f_scurve.legs)
    assert dur_s < 0.72 * dur_q  # S-curve saves >28% motion time

    scheduler = DropScheduler(route, 0, 0, 0.04, 0.25, 0.45, 6.0)
    previous = f_scurve.sample()
    events = []
    zero_accel_straight_samples = 0
    now_s = 0.0
    dt = 0.05
    for _ in range(5000):
        sample = f_scurve.sample()
        speed = math.hypot(sample.ve, sample.vn)
        accel = math.hypot(sample.ae, sample.an)
        if sample.phase == "WORK":
            assert speed <= 0.300001
            assert accel <= 0.350001
            if previous.phase == "WORK":
                assert math.hypot(sample.ae - previous.ae,
                                  sample.an - previous.an) / dt <= 1.08
            if route[sample.target_index].row_id == 2 and accel < 1e-6 and speed > 0.299:
                zero_accel_straight_samples += 1
        elif sample.phase == "TRANSIT":
            assert speed <= 2.000001
            assert accel <= 1.000001
            if previous.phase == "TRANSIT":
                assert math.hypot(sample.ae - previous.ae,
                                  sample.an - previous.an) / dt <= 1.58
        row = route[sample.target_index].row_id if sample.phase == "WORK" else None
        events.extend(scheduler.evaluate(
            now_s, sample.east, sample.north, sample.up,
            sample.ve, sample.vn, 0.0, row, sample.complete))
        previous = sample
        if sample.complete:
            break
        f_scurve.advance(dt)
        now_s += dt
    assert sample.complete
    assert zero_accel_straight_samples >= 250  # long steady 0-accel cruise!
    assert [(ev.kind, ev.waypoint.node_id) for ev in events] == [
        ("FIRE", "S1"), ("FIRE", "S2"), ("FIRE", "S3"), ("FIRE", "S4"),
        ("FIRE", "S5"), ("FIRE", "R2_1"), ("FIRE", "R2_2"),
        ("FIRE", "R2_3"), ("FIRE", "R2_4"),
    ]


def test_scurve7_lateral_accel_limit_slows_sharp_bend_but_preserves_straight_cruise():
    # Sharp gentle-bend inflection matching Z2_R18_P0426 (max_kappa ~0.77/m) + straight row
    raw = [
        MissionWaypoint(0, "DEPOT", "depot", -1, -2.0, 0.0, 2.0),
        MissionWaypoint(1, "B1", "service", 1, 0.50, 0.000, 2.0),
        MissionWaypoint(2, "B2", "service", 1, 0.91, -0.014, 2.0),
        MissionWaypoint(3, "B3", "service", 1, 1.12, 0.000, 2.0),
        MissionWaypoint(4, "B4", "service", 1, 1.77, 0.034, 2.0),
        MissionWaypoint(5, "ST1", "service", 2, 1.77, 0.600, 2.0),
        MissionWaypoint(6, "ST2", "service", 2, 0.50, 0.600, 2.0),
        MissionWaypoint(7, "DEPOT", "depot", -1, -2.0, 0.0, 2.0),
    ]
    route = build_flyby_route(
        raw, 0.1, -2.0, 4.0, preserve_order=True, row_axis="east",
        work_gap_threshold=1.74, max_row_lateral_span=0.5)
    f_unlim = RouteFollower(
        route, 0.3, 2.0, 0.20, 0.70, 0.50, 1.0, 0.8, 0.80,
        trajectory_profile="scurve7", work_lateral_accel_limit=0.0)
    f_lat = RouteFollower(
        route, 0.3, 2.0, 0.20, 0.70, 0.50, 1.0, 0.8, 0.80,
        trajectory_profile="scurve7", work_lateral_accel_limit=0.025)

    w_unlim = [leg for leg in f_unlim.legs if leg.phase == "WORK"]
    w_lat = [leg for leg in f_lat.legs if leg.phase == "WORK"]
    # Curved row 1 must slow down to honor a_lat <= 0.025 m/s^2
    assert w_lat[0].duration > w_unlim[0].duration + 1.0
    # Straight row 2 must have zero slowdown!
    assert math.isclose(w_lat[1].duration, w_unlim[1].duration, abs_tol=1e-9)

    # Verify actual sampled centripetal accel on curved row 1 stays <= 0.0251 m/s^2
    max_lat_a = 0.0
    while not f_lat.sample().complete:
        s = f_lat.sample()
        if s.phase == "WORK" and route[s.target_index].row_id == 1:
            vm = math.hypot(s.ve, s.vn)
            if vm > 1e-4:
                max_lat_a = max(max_lat_a, abs(s.ve * s.an - s.vn * s.ae) / vm)
        f_lat.advance(0.05)
    assert max_lat_a <= 0.0252
