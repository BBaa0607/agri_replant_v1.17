"""Timed ENU route sampling and one-shot drop decisions for SITL."""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class MissionWaypoint:
    """One route point with the metadata needed by the flight executor."""

    target_id: int
    node_id: str
    kind: str
    row_id: int
    east: float
    north: float
    up: float


def build_flyby_route(
    route: Sequence[MissionWaypoint], lead_distance: float,
    field_min_east: float, field_max_east: float,
    preserve_order: bool = False,
    row_axis: str = "east",
    work_gap_threshold: float = 0.0,
    max_row_lateral_span: float = 0.5,
    max_row_local_slope: float = 0.5,
    max_work_step_lateral_jump: float = 0.15,
) -> List[MissionWaypoint]:
    """
    Group one sortie by row and put every service point inside a work pass.

    Each row pass starts/ends beyond its outermost target, so a
    stop-to-stop trajectory never has zero speed at a service point.
    Gently curved real paddy rows are guarded by three complementary limits:
    whole-row lateral span, consecutive-point local slope, and per-step
    lateral jump inside each contiguous work pass (half row spacing).
    """
    if len(route) < 3 or route[0].kind != "depot" or route[-1].kind != "depot":
        raise ValueError("flyby route needs a closed depot-to-depot sortie")
    if row_axis not in ("east", "north"):
        raise ValueError("row_axis must be east or north")
    if lead_distance <= 0 or field_min_east >= field_max_east:
        raise ValueError("flyby lead and field bounds are invalid")
    if work_gap_threshold < 0:
        raise ValueError("work_gap_threshold must be nonnegative")
    if min(max_row_lateral_span, max_row_local_slope,
           max_work_step_lateral_jump) < 0:
        raise ValueError("row geometry tolerances must be nonnegative")
    if any(point.kind != "service" for point in route[1:-1]):
        raise ValueError("flyby row reorder requires service-only route interior")
    if any(point.row_id < 0 for point in route[1:-1]):
        raise ValueError("every service point needs a valid row ID")
    rows = {}
    row_runs = []
    along = (lambda point: point.east if row_axis == "east" else point.north)
    across = (lambda point: point.north if row_axis == "east" else point.east)
    for point in route[1:-1]:
        if not field_min_east <= along(point) <= field_max_east:
            raise ValueError("service point lies outside the declared row bounds")
        if not row_runs or row_runs[-1] != point.row_id:
            if preserve_order and point.row_id in row_runs:
                raise ValueError("C++ route revisits a row within one sortie")
            row_runs.append(point.row_id)
        rows.setdefault(point.row_id, []).append(point)
    for row_id, points in rows.items():
        if not preserve_order:
            points.sort(key=lambda point: (along(point), point.target_id))
        elif len(points) > 1:
            direction = 1 if along(points[-1]) >= along(points[0]) else -1
            if any(direction * (along(b) - along(a)) <= 0
                   for a, b in zip(points, points[1:])):
                raise ValueError(f"row {row_id} is not monotonic in C++ route")
        lateral_span = (max(across(point) for point in points)
                        - min(across(point) for point in points))
        if lateral_span > max_row_lateral_span + 1.0e-9:
            raise ValueError(
                f"row {row_id} lateral span {lateral_span:.3f} m exceeds "
                f"limit {max_row_lateral_span:.3f} m")
        for first_pt, second_pt in zip(points, points[1:]):
            d_along = abs(along(second_pt) - along(first_pt))
            d_across = abs(across(second_pt) - across(first_pt))
            if d_along <= 1.0e-9:
                if d_across > 1.0e-9:
                    raise ValueError(
                        f"row {row_id} has zero along-step with lateral jump "
                        f"{d_across:.3f} m")
                continue
            local_slope = d_across / d_along
            if local_slope > max_row_local_slope + 1.0e-9:
                raise ValueError(
                    f"row {row_id} local slope {local_slope:.3f} between "
                    f"{first_pt.node_id} and {second_pt.node_id} exceeds "
                    f"limit {max_row_local_slope:.3f}")

    ordered = [route[0]]
    remaining = set(rows)
    current = route[0]
    virtual_id = -1
    while remaining:
        candidates = []
        for row_id in (row_runs if preserve_order else sorted(remaining)):
            if row_id not in remaining:
                continue
            directions = (
                (1 if along(rows[row_id][-1]) >= along(rows[row_id][0]) else -1,)
                if preserve_order else (1, -1))
            for direction in directions:
                points = (rows[row_id] if preserve_order or direction == 1
                          else rows[row_id][::-1])
                entry_e = (max(field_min_east, along(points[0]) - lead_distance)
                           if direction == 1 else
                           min(field_max_east, along(points[0]) + lead_distance))
                exit_e = (min(field_max_east, along(points[-1]) + lead_distance)
                          if direction == 1 else
                          max(field_min_east, along(points[-1]) - lead_distance))
                if (abs(entry_e - along(points[0])) < 1.0e-6
                        or abs(exit_e - along(points[-1])) < 1.0e-6):
                    continue
                entry_x = entry_e if row_axis == "east" else across(points[0])
                entry_y = across(points[0]) if row_axis == "east" else entry_e
                distance = math.hypot(entry_x - current.east,
                                      entry_y - current.north)
                candidates.append((distance, row_id, direction,
                                   entry_e, exit_e, points))
        if not candidates:
            raise ValueError(
                "field boundary leaves no lead-in/out for remaining rows")
        _, row_id, direction, entry_e, exit_e, points = min(
            candidates, key=(
                (lambda item: row_runs.index(item[1])) if preserve_order
                else (lambda item: (item[0], item[1], item[2]))))
        chunks = []
        chunk = []
        for point in points:
            if (chunk and preserve_order and work_gap_threshold > 0 and
                    abs(along(point) - along(chunk[-1])) >
                    work_gap_threshold + 1.0e-12):
                chunks.append(chunk)
                chunk = []
            chunk.append(point)
        chunks.append(chunk)
        for segment_index, segment in enumerate(chunks):
            for first_pt, second_pt in zip(segment, segment[1:]):
                step_jump = abs(across(second_pt) - across(first_pt))
                if step_jump > max_work_step_lateral_jump + 1.0e-9:
                    raise ValueError(
                        f"row {row_id} work-segment lateral jump "
                        f"{step_jump:.3f} m between {first_pt.node_id} and "
                        f"{second_pt.node_id} exceeds limit "
                        f"{max_work_step_lateral_jump:.3f} m")
            first, last = segment[0], segment[-1]
            segment_entry = (max(field_min_east, along(first) - lead_distance)
                             if direction == 1 else
                             min(field_max_east, along(first) + lead_distance))
            segment_exit = (min(field_max_east, along(last) + lead_distance)
                            if direction == 1 else
                            max(field_min_east, along(last) - lead_distance))
            if (abs(segment_entry - along(first)) < 1.0e-6 or
                    abs(segment_exit - along(last)) < 1.0e-6):
                raise ValueError("field boundary leaves no work lead-in/out")
            slope_in = 0.0
            slope_out = 0.0
            if len(segment) >= 2:
                d_along_in = along(segment[1]) - along(first)
                if abs(d_along_in) > 1.0e-6:
                    slope_in = max(
                        -1.0, min(1.0, (across(segment[1]) - across(first)) / d_along_in))
                d_along_out = along(last) - along(segment[-2])
                if abs(d_along_out) > 1.0e-6:
                    slope_out = max(
                        -1.0, min(1.0, (across(last) - across(segment[-2])) / d_along_out))
            cross_entry = across(first) + slope_in * (segment_entry - along(first))
            cross_exit = across(last) + slope_out * (segment_exit - along(last))
            entry_point = MissionWaypoint(
                virtual_id, f"WORK_ENTRY_R{row_id}_{segment_index}",
                "work", row_id,
                segment_entry if row_axis == "east" else cross_entry,
                cross_entry if row_axis == "east" else segment_entry,
                first.up)
            virtual_id -= 1
            if segment_index:
                midpoint = MissionWaypoint(
                    virtual_id, f"TRANSIT_R{row_id}_{segment_index}",
                    "transit", -1,
                    (ordered[-1].east + entry_point.east) * 0.5,
                    (ordered[-1].north + entry_point.north) * 0.5,
                    first.up)
                virtual_id -= 1
                ordered.append(midpoint)
            ordered.append(entry_point)
            ordered.extend(segment)
            ordered.append(MissionWaypoint(
                virtual_id, f"WORK_EXIT_R{row_id}_{segment_index}",
                "work", row_id,
                segment_exit if row_axis == "east" else cross_exit,
                cross_exit if row_axis == "east" else segment_exit,
                last.up))
            virtual_id -= 1
        current = ordered[-1]
        remaining.remove(row_id)
    ordered.append(route[-1])
    return ordered


@dataclass(frozen=True)
class MotionSample:
    """Position, velocity and acceleration from one trajectory clock."""

    east: float
    north: float
    up: float
    ve: float
    vn: float
    ae: float
    an: float
    phase: str
    target_index: int
    complete: bool


def _solve_natural_cubic(
    knots: Sequence[float], values: Sequence[float],
) -> List[Tuple[float, float, float, float]]:
    """Solve a 1-D natural C2 cubic spline via the Thomas algorithm."""
    n_seg = len(knots) - 1
    if n_seg == 1:
        span = knots[1] - knots[0]
        return [(values[0], (values[1] - values[0]) / span, 0.0, 0.0)]
    h = [knots[i + 1] - knots[i] for i in range(n_seg)]
    m_count = n_seg - 1
    lower = [0.0] * m_count
    diag = [0.0] * m_count
    upper = [0.0] * m_count
    rhs = [0.0] * m_count
    for k in range(m_count):
        i = k + 1
        lower[k] = h[i - 1]
        diag[k] = 2.0 * (h[i - 1] + h[i])
        upper[k] = h[i]
        rhs[k] = 6.0 * (
            (values[i + 1] - values[i]) / h[i]
            - (values[i] - values[i - 1]) / h[i - 1]
        )
    for k in range(1, m_count):
        weight = lower[k] / diag[k - 1]
        diag[k] -= weight * upper[k - 1]
        rhs[k] -= weight * rhs[k - 1]
    interior = [0.0] * m_count
    interior[-1] = rhs[-1] / diag[-1]
    for k in range(m_count - 2, -1, -1):
        interior[k] = (rhs[k] - upper[k] * interior[k + 1]) / diag[k]
    second_deriv = [0.0] + interior + [0.0]
    coeffs: List[Tuple[float, float, float, float]] = []
    for i in range(n_seg):
        hi = h[i]
        a = values[i]
        b = ((values[i + 1] - values[i]) / hi
             - hi * (2.0 * second_deriv[i] + second_deriv[i + 1]) / 6.0)
        c = 0.5 * second_deriv[i]
        d = (second_deriv[i + 1] - second_deriv[i]) / (6.0 * hi)
        coeffs.append((a, b, c, d))
    return coeffs


class _PlanarCubicSpline:
    """Chord-length parameterized C2 cubic spline through planar waypoints."""

    def __init__(self, points: Sequence[Tuple[float, float]]) -> None:
        knots = [0.0]
        for first, second in zip(points, points[1:]):
            knots.append(knots[-1] + math.hypot(
                second[0] - first[0], second[1] - first[1]))
        self.knots = tuple(knots)
        self.length = knots[-1]
        self.ce = _solve_natural_cubic(knots, [pt[0] for pt in points])
        self.cn = _solve_natural_cubic(knots, [pt[1] for pt in points])

    def evaluate(
        self, arc: float,
    ) -> Tuple[float, float, float, float, float, float, float, float]:
        """Return (e, n, de/ds, dn/ds, d2e/ds2, d2n/ds2, d3e/ds3, d3n/ds3)."""
        s = max(0.0, min(self.length, arc))
        lo, hi = 0, len(self.ce) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if self.knots[mid + 1] < s:
                lo = mid + 1
            else:
                hi = mid
        tau = s - self.knots[lo]
        ae, be, ce, de = self.ce[lo]
        an, bn, cn, dn = self.cn[lo]
        east = ae + tau * (be + tau * (ce + tau * de))
        north = an + tau * (bn + tau * (cn + tau * dn))
        ep = be + tau * (2.0 * ce + 3.0 * tau * de)
        np_ = bn + tau * (2.0 * cn + 3.0 * tau * dn)
        epp = 2.0 * ce + 6.0 * tau * de
        npp = 2.0 * cn + 6.0 * tau * dn
        return east, north, ep, np_, epp, npp, 6.0 * de, 6.0 * dn


class _SCurveProfile:
    """
    Exact symmetric 7-segment jerk-limited S-curve with constant-speed cruise.

    Segments (durations and constant jerks):
      0: t_j, +J   (accel ramp-up)
      1: t_a,  0   (constant accel)
      2: t_j, -J   (accel ramp-down to cruise velocity)
      3: t_v,  0   (zero-acceleration constant-speed cruise)
      4: t_j, -J   (decel ramp-up)
      5: t_a,  0   (constant decel)
      6: t_j, +J   (decel ramp-down to rest)
    """

    def __init__(
        self, total_length: float, t_j: float, t_a: float, t_v: float,
        j_max: float,
    ) -> None:
        self.total_length = total_length
        self.t_j = t_j
        self.t_a = t_a
        self.t_v = t_v
        self.j_max = j_max
        self.duration = 4.0 * t_j + 2.0 * t_a + t_v

        raw_segs = (
            (t_j, j_max),
            (t_a, 0.0),
            (t_j, -j_max),
            (t_v, 0.0),
            (t_j, -j_max),
            (t_a, 0.0),
            (t_j, j_max),
        )
        segments: List[Tuple[float, float, float, float, float, float]] = []
        t_cur = 0.0
        s_cur = 0.0
        v_cur = 0.0
        a_cur = 0.0
        for seg_dur, jerk in raw_segs:
            if seg_dur <= 1.0e-12:
                continue
            segments.append((t_cur, seg_dur, s_cur, v_cur, a_cur, jerk))
            s_cur += (
                v_cur * seg_dur
                + 0.5 * a_cur * seg_dur * seg_dur
                + (jerk / 6.0) * (seg_dur ** 3)
            )
            v_cur += a_cur * seg_dur + 0.5 * jerk * seg_dur * seg_dur
            a_cur += jerk * seg_dur
            # Clean tiny floating-point residuals at symmetric phase transitions
            if abs(a_cur) < 1.0e-12:
                a_cur = 0.0
            if abs(v_cur) < 1.0e-12:
                v_cur = 0.0
            t_cur += seg_dur
        self.segments = tuple(segments)
        self.duration = t_cur

    @classmethod
    def from_limits(
        cls, distance: float, speed_limit: float,
        accel_limit: float, jerk_limit: float,
    ) -> "_SCurveProfile":
        if distance <= 1.0e-9:
            return cls(0.0, 0.0, 0.0, 0.0, jerk_limit)
        if speed_limit * jerk_limit >= accel_limit * accel_limit:
            t_j = accel_limit / jerk_limit
            t_a = speed_limit / accel_limit - t_j
            d_vel = speed_limit * (2.0 * t_j + t_a)
            d_acc = 2.0 * (accel_limit ** 3) / (jerk_limit * jerk_limit)
            if distance >= d_vel:
                t_v = (distance - d_vel) / speed_limit
                return cls(distance, t_j, t_a, t_v, jerk_limit)
            if distance >= d_acc:
                u = 0.5 * (-t_j + math.sqrt(t_j * t_j + 4.0 * distance / accel_limit))
                return cls(distance, t_j, max(0.0, u - t_j), 0.0, jerk_limit)
            t_j_tri = (distance / (2.0 * jerk_limit)) ** (1.0 / 3.0)
            return cls(distance, t_j_tri, 0.0, 0.0, jerk_limit)
        # Reaches speed_limit before accel_limit (triangular acceleration)
        t_j = math.sqrt(speed_limit / jerk_limit)
        d_vel = 2.0 * speed_limit * t_j
        if distance >= d_vel:
            t_v = (distance - d_vel) / speed_limit
            return cls(distance, t_j, 0.0, t_v, jerk_limit)
        t_j_tri = (distance / (2.0 * jerk_limit)) ** (1.0 / 3.0)
        return cls(distance, t_j_tri, 0.0, 0.0, jerk_limit)

    def scaled(self, factor: float) -> "_SCurveProfile":
        """Uniformly stretch time by ``factor >= 1`` (exact same length)."""
        if factor <= 1.0 + 1.0e-12:
            return self
        return _SCurveProfile(
            self.total_length,
            self.t_j * factor,
            self.t_a * factor,
            self.t_v * factor,
            self.j_max / (factor ** 3),
        )

    def evaluate(self, time_s: float) -> Tuple[float, float, float, float]:
        """Return (s, s_dot, s_ddot, s_dddot) at elapsed time ``time_s``."""
        if time_s <= 0.0 or not self.segments:
            return (0.0, 0.0, 0.0, 0.0)
        if time_s >= self.duration:
            return (self.total_length, 0.0, 0.0, 0.0)
        for t_start, seg_dur, s0, v0, a0, jerk in self.segments:
            if time_s <= t_start + seg_dur + 1.0e-12:
                tau = max(0.0, min(seg_dur, time_s - t_start))
                s = s0 + v0 * tau + 0.5 * a0 * tau * tau + (jerk / 6.0) * (tau ** 3)
                sd = v0 + a0 * tau + 0.5 * jerk * tau * tau
                sdd = a0 + jerk * tau
                return (
                    max(0.0, min(self.total_length, s)),
                    max(0.0, sd),
                    sdd,
                    jerk,
                )
        return (self.total_length, 0.0, 0.0, 0.0)


def scurve7_duration(
    distance: float, speed_limit: float,
    accel_limit: float, jerk_limit: float,
) -> float:
    """Exact duration (s) of a rest-to-rest 7-segment S-curve leg."""
    return _SCurveProfile.from_limits(
        distance, speed_limit, accel_limit, jerk_limit).duration


@dataclass
class _RouteLeg:
    """A continuous leg between rest points, straight or C2 curved along a row."""

    start_e: float
    start_n: float
    end_e: float
    end_n: float
    length: float
    phase: str
    target_hint: int
    vertices: List[Tuple[int, float]]
    waypoints: List[Tuple[float, float]]
    row_id: int = -1
    curved: bool = False
    spline: Optional[_PlanarCubicSpline] = None
    profile: Optional[_SCurveProfile] = None
    duration: float = 0.0


class RouteFollower:
    """Sample a continuous route with bounded speed, acceleration and jerk."""

    def __init__(
        self, route: Sequence[MissionWaypoint], work_speed: float,
        transit_speed: float, work_accel: float, transit_accel: float,
        jerk_limit: float, approach_distance: float,
        tracking_error_limit: float, transit_jerk_limit: Optional[float] = None,
        trajectory_profile: str = "quintic",
        work_lateral_accel_limit: float = 0.0,
    ) -> None:
        if len(route) < 2:
            raise ValueError("route needs at least two waypoints")
        if min(work_speed, transit_speed, work_accel, transit_accel,
               jerk_limit, approach_distance, tracking_error_limit) <= 0:
            raise ValueError("motion limits must be positive")
        if transit_jerk_limit is not None and transit_jerk_limit <= 0:
            raise ValueError("transit jerk limit must be positive")
        if work_lateral_accel_limit < 0:
            raise ValueError("work_lateral_accel_limit must be nonnegative")
        profile_name = trajectory_profile.strip().lower()
        if profile_name not in ("quintic", "scurve7"):
            raise ValueError(
                f"trajectory_profile must be 'quintic' or 'scurve7', got '{trajectory_profile}'")
        if any(abs(point.up - route[0].up) > 1.0e-6 for point in route):
            raise ValueError("all route points must share one flight altitude")
        self.route = tuple(route)
        self.work_speed = work_speed
        self.transit_speed = transit_speed
        self.work_accel = work_accel
        self.transit_accel = transit_accel
        self.jerk_limit = jerk_limit
        self.transit_jerk_limit = (
            jerk_limit if transit_jerk_limit is None else transit_jerk_limit)
        self.approach_distance = approach_distance
        self.tracking_error_limit = tracking_error_limit
        self.trajectory_profile = profile_name
        self.work_lateral_accel_limit = float(work_lateral_accel_limit)
        self.legs: List[_RouteLeg] = []

        for index in range(1, len(route)):
            first, second = route[index - 1], route[index]
            de, dn = second.east - first.east, second.north - first.north
            length = math.hypot(de, dn)
            if length < 1.0e-9:
                continue
            work = (first.kind in ("service", "work")
                    and second.kind in ("service", "work")
                    and first.row_id >= 0 and first.row_id == second.row_id)
            if work:
                self._add_piece(first.east, first.north,
                                second.east, second.north, "WORK", index, True,
                                first.row_id)
            elif second.kind == "service" and length > approach_distance:
                fraction = 1.0 - approach_distance / length
                mid_e = first.east + de * fraction
                mid_n = first.north + dn * fraction
                self._add_piece(first.east, first.north,
                                mid_e, mid_n, "TRANSIT", index, False)
                self._add_piece(mid_e, mid_n,
                                second.east, second.north,
                                "APPROACH", index, True)
            else:
                phase = "APPROACH" if second.kind == "service" else "TRANSIT"
                self._add_piece(first.east, first.north,
                                second.east, second.north, phase, index, True)

        if not self.legs:
            raise ValueError("route has no nonzero-length segment")
        for leg in self.legs:
            work_phase = leg.phase in ("WORK", "APPROACH")
            speed_limit = work_speed if work_phase else transit_speed
            accel_limit = work_accel if work_phase else transit_accel
            jerk_limit_for_leg = (self.jerk_limit if work_phase
                                  else self.transit_jerk_limit)
            if self.trajectory_profile == "scurve7":
                if leg.curved:
                    leg.spline = _PlanarCubicSpline(leg.waypoints)
                    leg.profile = self._curved_scurve_profile(
                        leg.spline, speed_limit, accel_limit, jerk_limit_for_leg,
                        self.work_lateral_accel_limit if work_phase else 0.0)
                else:
                    leg.profile = _SCurveProfile.from_limits(
                        leg.length, speed_limit, accel_limit, jerk_limit_for_leg)
                leg.duration = leg.profile.duration
            elif leg.curved:
                leg.spline = _PlanarCubicSpline(leg.waypoints)
                leg.duration = self._curved_leg_duration(
                    leg.spline, speed_limit, accel_limit, jerk_limit_for_leg)
            else:
                # Quintic smoothstep has max normalized |v|=1.875,
                # |a|=5.773503 and |jerk|=60 on [0, 1].
                leg.duration = max(
                    1.875 * leg.length / speed_limit,
                    math.sqrt(5.773503 * leg.length / accel_limit),
                    (60.0 * leg.length / jerk_limit_for_leg) ** (1.0 / 3.0),
                )
        self.leg_index = 0
        self.leg_time = 0.0

    @staticmethod
    def _curved_scurve_profile(
        spline: _PlanarCubicSpline, speed_limit: float,
        accel_limit: float, jerk_limit: float,
        lateral_accel_limit: float = 0.0,
    ) -> _SCurveProfile:
        """Time-scale a 7-segment S-curve so spline v, a, j and centripetal a_lat stay bounded."""
        base = _SCurveProfile.from_limits(
            spline.length, speed_limit, accel_limit, jerk_limit)
        if base.duration <= 1.0e-9:
            return base
        v_peak = 0.0
        a_peak = 0.0
        j_peak = 0.0
        a_lat_peak = 0.0
        n_knots = len(spline.knots)
        for t_start, seg_dur, s0, v0, a0, jerk in base.segments:
            # Dense sampling across long cruise segments ensures every cubic
            # spline sub-interval is inspected finely.
            is_cruise = (abs(jerk) < 1.0e-12 and abs(a0) < 1.0e-12)
            per_seg = max(24, 10 * n_knots) if is_cruise else max(24, 4 * n_knots)
            for step in range(per_seg + 1):
                tau = seg_dur * (step / per_seg)
                s = max(0.0, min(
                    spline.length,
                    s0 + v0 * tau + 0.5 * a0 * tau * tau + (jerk / 6.0) * (tau ** 3)))
                sd = max(0.0, v0 + a0 * tau + 0.5 * jerk * tau * tau)
                sdd = a0 + jerk * tau
                _, _, ep, np_, epp, npp, eppp, nppp = spline.evaluate(s)
                tangent_norm = math.hypot(ep, np_)
                v_peak = max(v_peak, tangent_norm * sd)
                a_peak = max(a_peak, math.hypot(
                    ep * sdd + epp * sd * sd, np_ * sdd + npp * sd * sd))
                j_peak = max(j_peak, math.hypot(
                    ep * jerk + 3.0 * epp * sd * sdd + eppp * (sd ** 3),
                    np_ * jerk + 3.0 * npp * sd * sdd + nppp * (sd ** 3)))
                if lateral_accel_limit > 0.0 and tangent_norm > 1.0e-9:
                    # Exact centripetal accel kappa * v^2 = |e'n'' - n'e''| / ||r'|| * sd^2
                    a_lat = abs(ep * npp - np_ * epp) / tangent_norm * (sd * sd)
                    a_lat_peak = max(a_lat_peak, a_lat)
        alpha = max(
            1.0,
            v_peak / speed_limit,
            math.sqrt(a_peak / accel_limit),
            (j_peak / jerk_limit) ** (1.0 / 3.0),
        )
        if lateral_accel_limit > 0.0 and a_lat_peak > lateral_accel_limit:
            max_lat_slowdown = max(1.0, speed_limit / 0.12)
            alpha_lat = min(max_lat_slowdown, math.sqrt(a_lat_peak / lateral_accel_limit))
            alpha = max(alpha, alpha_lat)
        if alpha > 1.0 + 1.0e-9:
            alpha *= 1.0005  # small discretization safety guard for curved splines
        return base.scaled(alpha)

    @staticmethod
    def _curved_leg_duration(
        spline: _PlanarCubicSpline, speed_limit: float,
        accel_limit: float, jerk_limit: float,
    ) -> float:
        """Compute minimum duration T satisfying v, a (incl. centripetal) and jerk limits."""
        total_len = spline.length
        samples = max(60, 12 * len(spline.knots))
        v1_peak = 0.0
        a1_peak = 0.0
        j1_peak = 0.0
        for step in range(samples + 1):
            u = step / samples
            u2, u3, u4, u5 = u * u, u ** 3, u ** 4, u ** 5
            s = total_len * (10.0 * u3 - 15.0 * u4 + 6.0 * u5)
            su = total_len * (30.0 * u2 - 60.0 * u3 + 30.0 * u4)
            suu = total_len * (60.0 * u - 180.0 * u2 + 120.0 * u3)
            suuu = total_len * (60.0 - 360.0 * u + 360.0 * u2)
            _, _, ep, np_, epp, npp, eppp, nppp = spline.evaluate(s)
            v1_peak = max(v1_peak, math.hypot(ep * su, np_ * su))
            a1_peak = max(a1_peak, math.hypot(
                ep * suu + epp * su * su, np_ * suu + npp * su * su))
            j1_peak = max(j1_peak, math.hypot(
                ep * suuu + 3.0 * epp * su * suu + eppp * su ** 3,
                np_ * suuu + 3.0 * npp * su * suu + nppp * su ** 3))
        return max(
            v1_peak / speed_limit,
            math.sqrt(a1_peak / accel_limit),
            (j1_peak / jerk_limit) ** (1.0 / 3.0),
        )

    def _add_piece(
        self, start_e: float, start_n: float,
        end_e: float, end_n: float, phase: str,
        target_index: int, is_vertex: bool, row_id: int = -1,
    ) -> None:
        length = math.hypot(end_e - start_e, end_n - start_n)
        if length < 1.0e-9:
            return
        if self.legs:
            previous = self.legs[-1]
            prev_a, prev_b = previous.waypoints[-2], previous.waypoints[-1]
            prev_seg_len = math.hypot(
                prev_b[0] - prev_a[0], prev_b[1] - prev_a[1])
            old_de = (prev_b[0] - prev_a[0]) / prev_seg_len
            old_dn = (prev_b[1] - prev_a[1]) / prev_seg_len
            new_de = (end_e - start_e) / length
            new_dn = (end_n - start_n) / length
            dot = old_de * new_de + old_dn * new_dn
            cross = abs(old_de * new_dn - old_dn * new_de)
            same_line = dot > 0.999999999 and cross < 1.0e-8
            same_curved_work = (
                phase == "WORK" and previous.phase == "WORK"
                and row_id >= 0 and previous.row_id == row_id
                and dot > 0.5)
            if previous.phase == phase and (same_line or same_curved_work):
                if not same_line:
                    previous.curved = True
                previous.end_e, previous.end_n = end_e, end_n
                previous.length += length
                previous.waypoints.append((end_e, end_n))
                if is_vertex:
                    previous.vertices.append((target_index, previous.length))
                return
        self.legs.append(_RouteLeg(
            start_e, start_n, end_e, end_n, length,
            phase, target_index,
            [(target_index, length)] if is_vertex else [],
            [(start_e, start_n), (end_e, end_n)],
            row_id=row_id))

    def sample(self) -> MotionSample:
        """Return one kinematically consistent setpoint at the current clock."""
        if self.leg_index >= len(self.legs):
            last = self.route[-1]
            return MotionSample(last.east, last.north, last.up, 0, 0, 0, 0,
                                "COMPLETE", len(self.route), True)
        leg = self.legs[self.leg_index]
        if leg.profile is not None:
            progress_m, speed, acceleration, _ = leg.profile.evaluate(self.leg_time)
        else:
            u = max(0.0, min(1.0, self.leg_time / leg.duration))
            u2, u3, u4, u5 = u * u, u ** 3, u ** 4, u ** 5
            progress = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
            speed = leg.length * (
                30.0 * u2 - 60.0 * u3 + 30.0 * u4) / leg.duration
            acceleration = leg.length * (
                60.0 * u - 180.0 * u2 + 120.0 * u3) / leg.duration ** 2
            progress_m = progress * leg.length
        target_index = leg.target_hint
        for route_index, vertex_distance in leg.vertices:
            if vertex_distance > progress_m + 1.0e-7:
                target_index = route_index
                break
            target_index = (
                route_index if vertex_distance >= leg.length - 1.0e-7
                else min(route_index + 1, len(self.route) - 1))
        if leg.spline is not None:
            east, north, ep, np_, epp, npp, _, _ = leg.spline.evaluate(
                progress_m)
            ve, vn = ep * speed, np_ * speed
            ae = ep * acceleration + epp * speed * speed
            an = np_ * acceleration + npp * speed * speed
            return MotionSample(
                east, north, self.route[0].up,
                ve, vn, ae, an, leg.phase, target_index, False,
            )
        de = (leg.end_e - leg.start_e) / leg.length
        dn = (leg.end_n - leg.start_n) / leg.length
        return MotionSample(
            leg.start_e + de * progress_m,
            leg.start_n + dn * progress_m,
            self.route[0].up,
            de * speed, dn * speed,
            de * acceleration, dn * acceleration,
            leg.phase, target_index, False,
        )

    def leg_entry_tangent(self, leg_index: int) -> Tuple[float, float]:
        """Return unit ENU tangent (ux, uy) at the start of ``leg_index``."""
        if leg_index < 0 or leg_index >= len(self.legs):
            return (1.0, 0.0)
        leg = self.legs[leg_index]
        if leg.spline is not None:
            _, _, ep, np_, _, _, _, _ = leg.spline.evaluate(0.0)
            norm = math.hypot(ep, np_)
            if norm > 1.0e-9:
                return (ep / norm, np_ / norm)
        de = leg.end_e - leg.start_e
        dn = leg.end_n - leg.start_n
        norm = math.hypot(de, dn)
        if norm > 1.0e-9:
            return (de / norm, dn / norm)
        return (1.0, 0.0)

    def advance(
        self, dt: float, stop_before_work: bool = False,
    ) -> MotionSample:
        """Move the trajectory clock; each leg meets the next at rest."""
        if dt <= 0 or dt > 0.25 or self.leg_index >= len(self.legs):
            return self.sample()
        remaining_dt = dt
        while remaining_dt > 1.0e-9 and self.leg_index < len(self.legs):
            leg = self.legs[self.leg_index]
            step = min(remaining_dt, leg.duration - self.leg_time)
            self.leg_time += step
            remaining_dt -= step
            if leg.duration - self.leg_time <= 1.0e-9:
                previous_phase = leg.phase
                self.leg_index += 1
                self.leg_time = 0.0
                if (stop_before_work
                        and previous_phase != "WORK"
                        and self.leg_index < len(self.legs)
                        and self.legs[self.leg_index].phase == "WORK"):
                    break
        return self.sample()


class WorkEntrySettlingGate:
    """Hold at a WORK leg entry until position, velocity and tilt settle.

    Supports either isotropic radial tolerances (when along-track tolerances
    are omitted) or row-aligned anisotropic tolerances (strict cross-track
    position/velocity gating with looser along-track bounds so harmless
    along-row lag does not stall entry while protecting target 1 lead-in).
    """

    def __init__(
        self,
        enabled: bool = True,
        position_tolerance_m: float = 0.025,
        speed_tolerance_mps: float = 0.04,
        tilt_tolerance_deg: float = 2.5,
        hold_duration_s: float = 0.20,
        timeout_s: float = 2.5,
        along_position_tolerance_m: Optional[float] = None,
        along_speed_tolerance_mps: Optional[float] = None,
    ) -> None:
        if min(position_tolerance_m, speed_tolerance_mps,
               tilt_tolerance_deg, timeout_s) <= 0:
            raise ValueError("settling gate tolerances and timeout must be positive")
        if hold_duration_s < 0:
            raise ValueError("settling gate hold duration must be nonnegative")
        if (along_position_tolerance_m is not None
                and along_position_tolerance_m <= 0):
            raise ValueError("along_position_tolerance_m must be positive")
        if (along_speed_tolerance_mps is not None
                and along_speed_tolerance_mps <= 0):
            raise ValueError("along_speed_tolerance_mps must be positive")
        self.enabled = bool(enabled)
        self.position_tolerance_m = float(position_tolerance_m)
        self.speed_tolerance_mps = float(speed_tolerance_mps)
        self.along_position_tolerance_m = (
            float(along_position_tolerance_m)
            if along_position_tolerance_m is not None else None
        )
        self.along_speed_tolerance_mps = (
            float(along_speed_tolerance_mps)
            if along_speed_tolerance_mps is not None else None
        )
        self.tilt_tolerance_deg = float(tilt_tolerance_deg)
        self.hold_duration_s = float(hold_duration_s)
        self.timeout_s = float(timeout_s)
        self.active = False
        self.started_at_s: Optional[float] = None
        self.within_since_s: Optional[float] = None
        self.hold_east = 0.0
        self.hold_north = 0.0
        self.hold_up = 0.0
        self.axis_east = 1.0
        self.axis_north = 0.0
        self.anisotropic = False
        self.leg_index = -1
        self.target_index = 0
        self.last_along_error_m = 0.0
        self.last_cross_error_m = 0.0
        self.last_along_vel_mps = 0.0
        self.last_cross_vel_mps = 0.0
        self.total_entries = 0
        self.settled_count = 0
        self.timeout_count = 0
        self.total_dwell_s = 0.0

    def begin(
        self, now_s: float, sample: MotionSample, leg_index: int,
        direction_enu: Optional[Tuple[float, float]] = None,
    ) -> None:
        """Start holding at the entry point of an upcoming WORK leg."""
        if not self.enabled:
            return
        self.active = True
        self.started_at_s = now_s
        self.within_since_s = None
        self.hold_east = sample.east
        self.hold_north = sample.north
        self.hold_up = sample.up
        self.anisotropic = False
        self.axis_east = 1.0
        self.axis_north = 0.0
        if (direction_enu is not None
                and (self.along_position_tolerance_m is not None
                     or self.along_speed_tolerance_mps is not None)):
            norm = math.hypot(direction_enu[0], direction_enu[1])
            if norm > 1.0e-9:
                self.axis_east = direction_enu[0] / norm
                self.axis_north = direction_enu[1] / norm
                self.anisotropic = True
        self.leg_index = leg_index
        self.target_index = sample.target_index
        self.last_along_error_m = 0.0
        self.last_cross_error_m = 0.0
        self.last_along_vel_mps = 0.0
        self.last_cross_vel_mps = 0.0
        self.total_entries += 1

    def hold_sample(self) -> MotionSample:
        """Return a stationary SETTLE reference at the active WORK entry."""
        return MotionSample(
            self.hold_east, self.hold_north, self.hold_up,
            0.0, 0.0, 0.0, 0.0, "SETTLE", self.target_index, False,
        )

    def update(
        self, now_s: float, east: float, north: float,
        ve: float, vn: float, tilt_deg: Optional[float],
    ) -> Optional[str]:
        """Evaluate vehicle convergence; return 'settled', 'timeout', or None."""
        if not self.active or self.started_at_s is None:
            return None
        de = east - self.hold_east
        dn = north - self.hold_north
        ux, uy = self.axis_east, self.axis_north
        nx, ny = -uy, ux
        self.last_along_error_m = de * ux + dn * uy
        self.last_cross_error_m = de * nx + dn * ny
        self.last_along_vel_mps = ve * ux + vn * uy
        self.last_cross_vel_mps = ve * nx + vn * ny
        tilt_ok = tilt_deg is None or tilt_deg <= self.tilt_tolerance_deg
        if self.anisotropic:
            along_pos_lim = (
                self.along_position_tolerance_m
                if self.along_position_tolerance_m is not None
                else self.position_tolerance_m
            )
            along_vel_lim = (
                self.along_speed_tolerance_mps
                if self.along_speed_tolerance_mps is not None
                else self.speed_tolerance_mps
            )
            within = (
                abs(self.last_cross_error_m) <= self.position_tolerance_m
                and abs(self.last_along_error_m) <= along_pos_lim
                and abs(self.last_cross_vel_mps) <= self.speed_tolerance_mps
                and abs(self.last_along_vel_mps) <= along_vel_lim
                and tilt_ok
            )
        else:
            pos_error = math.hypot(de, dn)
            speed = math.hypot(ve, vn)
            within = (
                pos_error <= self.position_tolerance_m
                and speed <= self.speed_tolerance_mps
                and tilt_ok
            )
        if within:
            if self.within_since_s is None:
                self.within_since_s = now_s
            if now_s - self.within_since_s >= self.hold_duration_s - 1.0e-9:
                self.total_dwell_s += max(0.0, now_s - self.started_at_s)
                self.settled_count += 1
                self.active = False
                self.started_at_s = None
                self.within_since_s = None
                return "settled"
        else:
            self.within_since_s = None

        if now_s - self.started_at_s >= self.timeout_s - 1.0e-9:
            self.total_dwell_s += max(0.0, now_s - self.started_at_s)
            self.timeout_count += 1
            self.active = False
            self.started_at_s = None
            self.within_since_s = None
            return "timeout"
        return None


@dataclass(frozen=True)
class DropDecision:
    """One irrevocable decision for a service target."""

    kind: str
    waypoint: MissionWaypoint
    predicted_east: float
    predicted_north: float
    release_east: float
    release_north: float
    release_ve: float
    release_vn: float
    release_height: float
    fall_time: float
    reason: str


class DropScheduler:
    """Trigger each service ID once when its projected impact reaches it."""

    def __init__(
        self, route: Sequence[MissionWaypoint], release_delay: float,
        outlet_below_vehicle: float, impact_tolerance: float,
        minimum_interval: float, maximum_speed: float,
        maximum_tilt_deg: float, offset_east: float = 0.0,
        offset_north: float = 0.0,
    ) -> None:
        if min(release_delay, outlet_below_vehicle, minimum_interval) < 0:
            raise ValueError("drop timings and outlet offset must be nonnegative")
        if min(impact_tolerance, maximum_speed, maximum_tilt_deg) <= 0:
            raise ValueError("drop tolerances must be positive")
        self.route = tuple(route)
        self.service_indices = [i for i, point in enumerate(route)
                                if point.kind == "service"]
        self.row_rank = {}
        for point in route:
            if point.kind == "service" and point.row_id not in self.row_rank:
                self.row_rank[point.row_id] = len(self.row_rank)
        self.next_service = 0
        self.last_release_time = -math.inf
        self.release_delay = release_delay
        self.outlet_below_vehicle = outlet_below_vehicle
        self.impact_tolerance = impact_tolerance
        self.minimum_interval = minimum_interval
        self.maximum_speed = maximum_speed
        self.maximum_tilt_deg = maximum_tilt_deg
        self.offset_east = offset_east
        self.offset_north = offset_north

    def evaluate(
        self, now_s: float, east: float, north: float, up: float,
        ve: float, vn: float, tilt_deg: Optional[float],
        active_row_id: Optional[int], route_complete: bool = False,
    ) -> List[DropDecision]:
        """Decide using actual aircraft state, never a planned setpoint."""
        decisions: List[DropDecision] = []
        height = max(0.0, up - self.outlet_below_vehicle)
        if height < 0.2:
            return decisions
        fall_time = math.sqrt(2.0 * height / 9.80665)
        release_e = east + ve * self.release_delay + self.offset_east
        release_n = north + vn * self.release_delay + self.offset_north
        impact_e = release_e + ve * fall_time
        impact_n = release_n + vn * fall_time
        speed = math.hypot(ve, vn)

        while self.next_service < len(self.service_indices):
            route_index = self.service_indices[self.next_service]
            target = self.route[route_index]
            if not route_complete:
                if active_row_id is None:
                    break
                active_rank = self.row_rank.get(active_row_id)
                target_rank = self.row_rank[target.row_id]
                if active_rank is None or target_rank > active_rank:
                    break
                if target_rank < active_rank:
                    decisions.append(DropDecision(
                        "MISSED", target, impact_e, impact_n,
                        release_e, release_n,
                        ve, vn, height, fall_time, "work pass ended"))
                    self.next_service += 1
                    continue
            else:
                decisions.append(DropDecision(
                    "MISSED", target, impact_e, impact_n,
                    release_e, release_n,
                    ve, vn, height, fall_time, "route completed without release"))
                self.next_service += 1
                continue
            previous = self.route[route_index - 1]
            de, dn = target.east - previous.east, target.north - previous.north
            length = math.hypot(de, dn)
            if length < 1.0e-9:
                self.next_service += 1
                continue
            along = ((impact_e - target.east) * de
                     + (impact_n - target.north) * dn) / length
            error = math.hypot(impact_e - target.east,
                               impact_n - target.north)
            ready = (error <= self.impact_tolerance
                     and speed <= self.maximum_speed
                     and tilt_deg is not None
                     and tilt_deg <= self.maximum_tilt_deg
                     and now_s - self.last_release_time >= self.minimum_interval)
            if ready:
                decisions.append(DropDecision(
                    "FIRE", target, impact_e, impact_n,
                    release_e, release_n,
                    ve, vn, height, fall_time, "predicted impact within tolerance"))
                self.last_release_time = now_s
                self.next_service += 1
                break  # Do not issue two releases in one control tick.
            if along > self.impact_tolerance:
                reason = ("speed/tilt/interval gate or impact error"
                          if error <= self.impact_tolerance else "impact window passed")
                decisions.append(DropDecision(
                    "MISSED", target, impact_e, impact_n,
                    release_e, release_n,
                    ve, vn, height, fall_time, reason))
                self.next_service += 1
                continue
            break
        return decisions
