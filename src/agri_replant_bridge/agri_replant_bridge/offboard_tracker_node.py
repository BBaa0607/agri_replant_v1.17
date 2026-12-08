#!/usr/bin/env python3
"""Execute one local ENU route through PX4 Offboard position setpoints."""

import csv
import math
import os
from pathlib import Path
from typing import List, Tuple

import rclpy
from agri_replant_msgs.msg import AgriDropCommand, AgriDropFeedback, AgriTargets
from nav_msgs.msg import Path as RosPath
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleAttitude,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from .mission_control import (
    DropScheduler, MissionWaypoint, RouteFollower, WorkEntrySettlingGate,
    build_flyby_route,
)


RoutePoint = Tuple[float, float, float]


def _px4_topic(name: str, msg_type: type) -> str:
    """Use the topic suffix required by versioned PX4 ROS 2 messages."""
    version = getattr(msg_type, "MESSAGE_VERSION", 0)
    return f"{name}_v{version}" if version else name


class MissionState:
    """Names used by the small Offboard mission state machine."""

    WAIT_PATH = "WAIT_PATH"
    PRESTREAM = "PRESTREAM"
    WAIT_OFFBOARD = "WAIT_OFFBOARD"
    TAKEOFF = "TAKEOFF"
    MISSION = "MISSION"
    LANDING = "LANDING"
    COMPLETE = "COMPLETE"
    ABORT = "ABORT"


class OffboardTrackerNode(Node):
    """Convert an ENU ``nav_msgs/Path`` into PX4 NED setpoints."""

    def __init__(self) -> None:
        super().__init__("agri_replant_offboard")

        self.declare_parameter("path_topic", "/agri_replant/planned_path")
        self.declare_parameter("targets_topic", "/agri_replant/targets")
        self.declare_parameter("accept_untyped_path", False)
        self.declare_parameter("control_rate_hz", 20.0)
        self.declare_parameter("waypoint_tolerance_m", 0.35)
        self.declare_parameter("altitude_tolerance_m", 0.35)
        self.declare_parameter("offboard_prestream_cycles", 20)
        self.declare_parameter("command_retry_s", 2.0)
        self.declare_parameter("takeoff_timeout_s", 30.0)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("auto_arm", True)
        self.declare_parameter("log_dir", "")
        self.declare_parameter("work_speed_mps", 0.3)
        self.declare_parameter("transit_speed_mps", 1.0)
        self.declare_parameter("work_accel_mps2", 0.5)
        self.declare_parameter("transit_accel_mps2", 1.0)
        self.declare_parameter("jerk_limit_mps3", 2.0)
        self.declare_parameter("transit_jerk_limit_mps3", 4.0)
        self.declare_parameter("trajectory_profile", "quintic")
        self.declare_parameter("work_lateral_accel_limit_mps2", 0.0)
        self.declare_parameter("approach_distance_m", 1.0)
        self.declare_parameter("flyby_row_reorder", True)
        self.declare_parameter("flyby_preserve_order", False)
        self.declare_parameter("row_axis", "east")
        self.declare_parameter("field_min_along_m", 1.0e9)
        self.declare_parameter("field_max_along_m", 1.0e9)
        self.declare_parameter("work_lead_distance_m", 0.1)
        self.declare_parameter("work_gap_threshold_m", 0.3)
        self.declare_parameter("max_row_lateral_span_m", 0.5)
        self.declare_parameter("max_row_local_slope", 0.5)
        self.declare_parameter("max_work_step_lateral_jump_m", 0.15)
        self.declare_parameter("field_min_east_m", -0.4)
        self.declare_parameter("field_max_east_m", 30.0)
        self.declare_parameter("max_execution_duration_s", 460.0)
        self.declare_parameter("max_tracking_error_m", 0.5)
        self.declare_parameter("fixed_yaw_ned_rad", 0.0)
        self.declare_parameter("yaw_mode", "hold_initial")
        self.declare_parameter("work_tilt_limit_deg", 10.0)
        self.declare_parameter("release_delay_s", 0.0)
        self.declare_parameter("outlet_below_vehicle_m", 0.0)
        self.declare_parameter("impact_tolerance_m", 0.04)
        self.declare_parameter("minimum_release_interval_s", 0.25)
        self.declare_parameter("maximum_release_speed_mps", 0.45)
        self.declare_parameter("drop_offset_east_m", 0.0)
        self.declare_parameter("drop_offset_north_m", 0.0)
        self.declare_parameter("align_depot_to_initial_position", True)
        self.declare_parameter("work_entry_settle_enabled", True)
        self.declare_parameter("work_entry_settle_pos_m", 0.025)
        self.declare_parameter("work_entry_settle_along_pos_m", 0.10)
        self.declare_parameter("work_entry_settle_vel_mps", 0.04)
        self.declare_parameter("work_entry_settle_along_vel_mps", 0.12)
        self.declare_parameter("work_entry_settle_tilt_deg", 2.5)
        self.declare_parameter("work_entry_settle_hold_s", 0.20)
        self.declare_parameter("work_entry_settle_timeout_s", 2.5)

        self.path_topic = str(self.get_parameter("path_topic").value)
        self.targets_topic = str(self.get_parameter("targets_topic").value)
        self.accept_untyped_path = bool(
            self.get_parameter("accept_untyped_path").value)
        self.control_rate_hz = float(
            self.get_parameter("control_rate_hz").value)
        self.waypoint_tolerance_m = float(
            self.get_parameter("waypoint_tolerance_m").value)
        self.altitude_tolerance_m = float(
            self.get_parameter("altitude_tolerance_m").value)
        self.prestream_cycles = int(
            self.get_parameter("offboard_prestream_cycles").value)
        self.command_retry_s = float(
            self.get_parameter("command_retry_s").value)
        self.takeoff_timeout_s = float(
            self.get_parameter("takeoff_timeout_s").value)
        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.auto_arm = bool(self.get_parameter("auto_arm").value)
        self.work_speed_mps = float(self.get_parameter("work_speed_mps").value)
        self.transit_speed_mps = float(self.get_parameter("transit_speed_mps").value)
        self.work_accel_mps2 = float(self.get_parameter("work_accel_mps2").value)
        self.transit_accel_mps2 = float(self.get_parameter("transit_accel_mps2").value)
        self.jerk_limit_mps3 = float(self.get_parameter("jerk_limit_mps3").value)
        self.transit_jerk_limit_mps3 = float(
            self.get_parameter("transit_jerk_limit_mps3").value)
        self.trajectory_profile = str(
            self.get_parameter("trajectory_profile").value).strip().lower() or "quintic"
        self.work_lateral_accel_limit_mps2 = float(
            self.get_parameter("work_lateral_accel_limit_mps2").value)
        self.approach_distance_m = float(self.get_parameter("approach_distance_m").value)
        self.flyby_row_reorder = bool(
            self.get_parameter("flyby_row_reorder").value)
        self.flyby_preserve_order = bool(
            self.get_parameter("flyby_preserve_order").value)
        self.row_axis = str(self.get_parameter("row_axis").value)
        self.work_lead_distance_m = float(
            self.get_parameter("work_lead_distance_m").value)
        self.work_gap_threshold_m = float(
            self.get_parameter("work_gap_threshold_m").value)
        self.max_row_lateral_span_m = float(
            self.get_parameter("max_row_lateral_span_m").value)
        self.max_row_local_slope = float(
            self.get_parameter("max_row_local_slope").value)
        self.max_work_step_lateral_jump_m = float(
            self.get_parameter("max_work_step_lateral_jump_m").value)
        self.field_min_east_m = float(
            self.get_parameter("field_min_east_m").value)
        self.field_max_east_m = float(
            self.get_parameter("field_max_east_m").value)
        generic_min = float(self.get_parameter("field_min_along_m").value)
        generic_max = float(self.get_parameter("field_max_along_m").value)
        if generic_min < 1.0e8 and generic_max < 1.0e8:
            self.field_min_east_m = generic_min
            self.field_max_east_m = generic_max
        self.max_execution_duration_s = float(
            self.get_parameter("max_execution_duration_s").value)
        self.max_tracking_error_m = float(self.get_parameter("max_tracking_error_m").value)
        self.fixed_yaw_ned_rad = float(self.get_parameter("fixed_yaw_ned_rad").value)
        self.yaw_mode = str(self.get_parameter("yaw_mode").value)
        self.work_tilt_limit_deg = float(self.get_parameter("work_tilt_limit_deg").value)
        self.release_delay_s = float(self.get_parameter("release_delay_s").value)
        self.outlet_below_vehicle_m = float(
            self.get_parameter("outlet_below_vehicle_m").value)
        self.impact_tolerance_m = float(self.get_parameter("impact_tolerance_m").value)
        self.minimum_release_interval_s = float(
            self.get_parameter("minimum_release_interval_s").value)
        self.maximum_release_speed_mps = float(
            self.get_parameter("maximum_release_speed_mps").value)
        self.drop_offset_east_m = float(
            self.get_parameter("drop_offset_east_m").value)
        self.drop_offset_north_m = float(
            self.get_parameter("drop_offset_north_m").value)
        self.align_depot_to_initial_position = bool(
            self.get_parameter("align_depot_to_initial_position").value)
        self.work_entry_settle_enabled = bool(
            self.get_parameter("work_entry_settle_enabled").value)
        self.work_entry_settle_pos_m = float(
            self.get_parameter("work_entry_settle_pos_m").value)
        self.work_entry_settle_along_pos_m = float(
            self.get_parameter("work_entry_settle_along_pos_m").value)
        self.work_entry_settle_vel_mps = float(
            self.get_parameter("work_entry_settle_vel_mps").value)
        self.work_entry_settle_along_vel_mps = float(
            self.get_parameter("work_entry_settle_along_vel_mps").value)
        self.work_entry_settle_tilt_deg = float(
            self.get_parameter("work_entry_settle_tilt_deg").value)
        self.work_entry_settle_hold_s = float(
            self.get_parameter("work_entry_settle_hold_s").value)
        self.work_entry_settle_timeout_s = float(
            self.get_parameter("work_entry_settle_timeout_s").value)

        if self.control_rate_hz < 2.0:
            raise ValueError("control_rate_hz 必须不小于 2 Hz")
        if self.prestream_cycles < 10:
            raise ValueError("offboard_prestream_cycles 至少为 10")
        if self.yaw_mode not in ("hold_initial", "fixed"):
            raise ValueError("yaw_mode must be hold_initial or fixed")
        if self.max_execution_duration_s <= 0:
            raise ValueError("max_execution_duration_s must be positive")
        nominal_tilt_accel = (9.80665 * math.tan(
            math.radians(self.work_tilt_limit_deg)) * 0.6)
        if nominal_tilt_accel <= 0:
            raise ValueError("work_tilt_limit_deg must be positive")
        self.work_accel_mps2 = min(self.work_accel_mps2,
                                   nominal_tilt_accel)

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        path_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        event_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            _px4_topic("/fmu/in/offboard_control_mode", OffboardControlMode),
            px4_qos)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            _px4_topic("/fmu/in/trajectory_setpoint", TrajectorySetpoint),
            px4_qos)
        self.command_pub = self.create_publisher(
            VehicleCommand,
            _px4_topic("/fmu/in/vehicle_command", VehicleCommand),
            px4_qos)
        self.position_sub = self.create_subscription(
            VehicleLocalPosition,
            _px4_topic("/fmu/out/vehicle_local_position", VehicleLocalPosition),
            self._position_callback,
            px4_qos,
        )
        self.status_sub = self.create_subscription(
            VehicleStatus,
            _px4_topic("/fmu/out/vehicle_status", VehicleStatus),
            self._status_callback,
            px4_qos,
        )
        self.path_sub = self.create_subscription(
            RosPath, self.path_topic, self._path_callback, path_qos)
        self.targets_sub = self.create_subscription(
            AgriTargets, self.targets_topic, self._targets_callback, path_qos)
        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            _px4_topic("/fmu/out/vehicle_attitude", VehicleAttitude),
            self._attitude_callback, px4_qos)
        self.drop_pub = self.create_publisher(
            AgriDropCommand, "/agri_replant/drop_command", event_qos)
        self.drop_feedback_sub = self.create_subscription(
            AgriDropFeedback, "/agri_replant/drop_feedback",
            self._drop_feedback_callback, event_qos)

        self.state = MissionState.WAIT_PATH
        self.route_enu: List[RoutePoint] = []
        self.route_rejected = False
        self.route_meta: List[MissionWaypoint] = []
        self.follower = None
        self.settle_gate = None
        self.drop_scheduler = None
        self.current_tilt_deg = None
        self.yaw_reference_ned = (
            self.fixed_yaw_ned_rad if self.yaw_mode == "fixed" else None)
        self.last_motion_update_s = None
        self.tracking_violation_since_s = None
        self.work_tilt_violation_since_s = None
        self.drop_commanded_ids = set()
        self.drop_feedback_ids = set()
        self.drop_missed_ids = set()
        self.mission_id = str(self._now_us())
        self.waypoint_index = 0
        self.current_ned = [0.0, 0.0, 0.0]
        self.current_velocity_ned = [0.0, 0.0, 0.0]
        self.got_position = False
        self.px4_to_field_offset_east = 0.0
        self.px4_to_field_offset_north = 0.0
        self.depot_aligned = False
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.armed = False
        self.prestream_count = 0
        self.last_command_time_s = 0.0
        self.state_start_time_s = self._now_s()
        self.wait_message_printed = False
        self.manual_message_printed = False

        self.log_file, self.log_writer = self._open_log()
        self.drop_log_file, self.drop_log_writer = self._open_drop_log()
        self.log_row_count = 0
        self.timer = self.create_timer(
            1.0 / self.control_rate_hz, self._timer_callback)

        self.get_logger().info(
            "Offboard executor ready; auto_start=%s, waiting for %s"
            % (self.auto_start,
               self.path_topic if self.accept_untyped_path else self.targets_topic))
        if not self.auto_start:
            self.get_logger().warn(
                "安全默认值 auto_start=false：航线会加载，但不会自动切模态或解锁。"
                "确认 SITL/安全区域后设置 auto_start:=true。")

    def _open_log(self):
        raw_dir = str(self.get_parameter("log_dir").value)
        if not raw_dir:
            raise ValueError(
                "log_dir 参数不能为空；请将其设置为本次实验的 execution 目录")
        log_dir = Path(os.path.expanduser(raw_dir))
        log_dir.mkdir(parents=True, exist_ok=True)
        log_path = log_dir / "offboard_flight.csv"
        handle = log_path.open("x", newline="", encoding="utf-8")
        writer = csv.writer(handle)
        writer.writerow([
            "timestamp_us", "state", "waypoint_index",
            "north_m", "east_m", "down_m",
            "vn_mps", "ve_mps", "vd_mps", "nav_state", "armed",
            "phase", "tilt_deg", "reference_north_m", "reference_east_m",
            "reference_vn_mps", "reference_ve_mps",
            "reference_an_mps2", "reference_ae_mps2",
        ])
        handle.flush()
        self.get_logger().info(f"Flight log: {log_path}")
        return handle, writer

    def _open_drop_log(self):
        log_dir = Path(os.path.expanduser(
            str(self.get_parameter("log_dir").value)))
        log_dir.mkdir(parents=True, exist_ok=True)
        log_path = log_dir / "drop_events.csv"
        handle = log_path.open("x", newline="", encoding="utf-8")
        writer = csv.writer(handle)
        writer.writerow([
            "timestamp_us", "event", "target_id", "node_id",
            "target_east_m", "target_north_m",
            "trigger_east_m", "trigger_north_m",
            "trigger_speed_mps", "trigger_tilt_deg",
            "release_east_m", "release_north_m",
            "release_ve_mps", "release_vn_mps", "release_height_m",
            "predicted_east_m", "predicted_north_m",
            "feedback_east_m", "feedback_north_m", "error_m", "detail",
        ])
        handle.flush()
        self.get_logger().info(f"Drop-event log: {log_path}")
        return handle, writer

    def _now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1.0e9

    def _position_callback(self, message: VehicleLocalPosition) -> None:
        if not (message.xy_valid and message.z_valid):
            return
        values = [message.x, message.y, message.z]
        if not all(math.isfinite(value) for value in values):
            return
        self.current_ned = values
        if (message.v_xy_valid
                and math.isfinite(message.vx) and math.isfinite(message.vy)):
            self.current_velocity_ned[0] = message.vx
            self.current_velocity_ned[1] = message.vy
        if message.v_z_valid and math.isfinite(message.vz):
            self.current_velocity_ned[2] = message.vz
        self.got_position = True

    def _attitude_callback(self, message: VehicleAttitude) -> None:
        q = message.q
        if len(q) != 4 or not all(math.isfinite(value) for value in q):
            return
        norm = math.sqrt(sum(value * value for value in q))
        if norm < 1.0e-6:
            return
        x, y = q[1] / norm, q[2] / norm
        cosine = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
        self.current_tilt_deg = math.degrees(math.acos(cosine))
        if self.yaw_reference_ned is None:
            w, z = q[0] / norm, q[3] / norm
            self.yaw_reference_ned = math.atan2(
                2.0 * (w * z + x * y),
                1.0 - 2.0 * (y * y + z * z))

    def _status_callback(self, message: VehicleStatus) -> None:
        self.nav_state = message.nav_state
        self.armed = (
            message.arming_state == VehicleStatus.ARMING_STATE_ARMED)

    def _path_callback(self, message: RosPath) -> None:
        if not self.accept_untyped_path:
            return
        if self.route_enu or self.route_rejected:
            return
        if len(message.poses) < 2:
            self.get_logger().error("收到的航线少于 2 个航点，已拒绝")
            return

        route = []
        for index, pose_stamped in enumerate(message.poses):
            position = pose_stamped.pose.position
            point = (float(position.x), float(position.y), float(position.z))
            if not all(math.isfinite(value) for value in point):
                self.get_logger().error(f"航点 {index} 包含非有限数，已拒绝")
                return
            if point[2] <= 0.0:
                self.get_logger().error(f"航点 {index} 的 ENU 高度必须大于 0")
                return
            route.append(point)

        start = route[0]
        end = route[-1]
        if math.hypot(start[0] - end[0], start[1] - end[1]) > 0.05:
            self.get_logger().error("航线不是 DEPOT 闭环，已拒绝")
            return

        self.route_enu = route
        self.route_meta = [
            MissionWaypoint(index, f"untyped_{index}",
                            "depot" if index in (0, len(route) - 1) else "transit",
                            -1, *point)
            for index, point in enumerate(route)
        ]
        self._prepare_route()
        motion_duration_s = sum(leg.duration for leg in self.follower.legs)
        if motion_duration_s > self.max_execution_duration_s:
            self.get_logger().error(
                "Untyped route rejected: %.1f s exceeds %.1f s budget"
                % (motion_duration_s, self.max_execution_duration_s))
            self.route_rejected = True
            self.route_enu = []
            self.route_meta = []
            self.follower = None
            return
        self.get_logger().warn(
            "Untyped nav_msgs/Path loaded: drop events are disabled")
        self.get_logger().info(
            f"Loaded closed ENU route with {len(route)} waypoints; "
            f"depot=({start[0]:.2f}, {start[1]:.2f}), "
            f"altitude={start[2]:.2f} m")

    def _targets_callback(self, message: AgriTargets) -> None:
        if self.route_enu or self.route_rejected:
            return
        if len(message.targets) < 2:
            self.get_logger().error("Typed route has fewer than two waypoints")
            return
        route = []
        ids = set()
        for index, target in enumerate(message.targets):
            if not all(math.isfinite(v) for v in
                       (target.x, target.y, target.z)) or target.z <= 0.0:
                self.get_logger().error(f"Invalid typed waypoint {index}")
                return
            if target.id in ids:
                self.get_logger().error(f"Duplicate target ID {target.id}")
                return
            ids.add(target.id)
            kind = target.kind.lower()
            if kind not in ("depot", "service", "transit"):
                self.get_logger().error(f"Invalid waypoint kind: {target.kind}")
                return
            if kind == "service" and not target.node_id:
                self.get_logger().error(f"Service target {target.id} has no node ID")
                return
            route.append(MissionWaypoint(
                target.id, target.node_id, kind, target.row_id,
                target.x, target.y, target.z))
        if route[0].kind != "depot" or route[-1].kind != "depot":
            self.get_logger().error("Typed route must begin and end at DEPOT")
            return
        if math.hypot(route[0].east - route[-1].east,
                      route[0].north - route[-1].north) > 0.05:
            self.get_logger().error("Typed route is not closed")
            return
        service_count = sum(p.kind == "service" for p in route)
        if self.flyby_row_reorder and service_count:
            try:
                route = build_flyby_route(
                    route, self.work_lead_distance_m,
                    self.field_min_east_m, self.field_max_east_m,
                    preserve_order=self.flyby_preserve_order,
                    row_axis=self.row_axis,
                    work_gap_threshold=(self.work_gap_threshold_m
                                        if self.flyby_preserve_order else 0.0),
                    max_row_lateral_span=self.max_row_lateral_span_m,
                    max_row_local_slope=self.max_row_local_slope,
                    max_work_step_lateral_jump=(
                        self.max_work_step_lateral_jump_m))
            except ValueError as error:
                self.get_logger().error(f"Flyby route rejected: {error}")
                self.route_rejected = True
                return
        self.route_meta = route
        self.route_enu = [(p.east, p.north, p.up) for p in route]
        self._prepare_route()
        if service_count and self.drop_scheduler is None:
            self.get_logger().warn(
                "flyby_row_reorder=false: drop events disabled for the raw route")
        motion_duration_s = sum(leg.duration for leg in self.follower.legs)
        if motion_duration_s > self.max_execution_duration_s:
            self.get_logger().error(
                "Execution route rejected: %.1f s exceeds %.1f s budget; "
                "repartition the sortie before flight"
                % (motion_duration_s, self.max_execution_duration_s))
            self.route_rejected = True
            self.route_meta = []
            self.route_enu = []
            self.follower = None
            self.settle_gate = None
            self.drop_scheduler = None
            return
        self._write_execution_route()
        settle_state = (
            "enabled" if self.work_entry_settle_enabled else "disabled")
        self.get_logger().info(
            f"Typed execution route loaded: {len(route)} waypoints, "
            f"{service_count} service targets, "
            f"profile={self.trajectory_profile}, "
            f"drop events {'enabled' if self.drop_scheduler else 'disabled'}, "
            f"work-entry settle {settle_state}, "
            f"estimated motion {motion_duration_s:.1f} s")

    def _write_execution_route(self) -> None:
        path = Path(os.path.expanduser(
            str(self.get_parameter("log_dir").value))) / "execution_route.csv"
        with path.open("x", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow([
                "sequence", "target_id", "node_id", "kind", "row_id",
                "east_m", "north_m", "altitude_m",
            ])
            for sequence, point in enumerate(self.route_meta):
                writer.writerow([
                    sequence, point.target_id, point.node_id, point.kind,
                    point.row_id, point.east, point.north, point.up,
                ])
        self.get_logger().info(f"Execution route: {path}")

    def _prepare_route(self) -> None:
        self.follower = RouteFollower(
            self.route_meta, self.work_speed_mps, self.transit_speed_mps,
            self.work_accel_mps2, self.transit_accel_mps2,
            self.jerk_limit_mps3, self.approach_distance_m,
            self.max_tracking_error_m, self.transit_jerk_limit_mps3,
            trajectory_profile=self.trajectory_profile,
            work_lateral_accel_limit=self.work_lateral_accel_limit_mps2)
        self.settle_gate = WorkEntrySettlingGate(
            enabled=self.work_entry_settle_enabled,
            position_tolerance_m=self.work_entry_settle_pos_m,
            speed_tolerance_mps=self.work_entry_settle_vel_mps,
            tilt_tolerance_deg=self.work_entry_settle_tilt_deg,
            hold_duration_s=self.work_entry_settle_hold_s,
            timeout_s=self.work_entry_settle_timeout_s,
            along_position_tolerance_m=(
                self.work_entry_settle_along_pos_m
                if self.work_entry_settle_along_pos_m > 0.0 else None),
            along_speed_tolerance_mps=(
                self.work_entry_settle_along_vel_mps
                if self.work_entry_settle_along_vel_mps > 0.0 else None),
        )
        self.drop_scheduler = None
        if self.flyby_row_reorder and any(
                point.kind == "service" for point in self.route_meta):
            self.drop_scheduler = DropScheduler(
                self.route_meta, self.release_delay_s,
                self.outlet_below_vehicle_m, self.impact_tolerance_m,
                self.minimum_release_interval_s,
                self.maximum_release_speed_mps, self.work_tilt_limit_deg,
                self.drop_offset_east_m, self.drop_offset_north_m)

    def _publish_offboard_mode(self) -> None:
        message = OffboardControlMode()
        message.timestamp = self._now_us()
        message.position = True
        message.velocity = False
        message.acceleration = False
        message.attitude = False
        message.body_rate = False
        message.thrust_and_torque = False
        message.direct_actuator = False
        self.offboard_pub.publish(message)

    def _publish_setpoint_ned(
            self, north: float, east: float, down: float,
            yaw_ned: float = None,
            velocity_ned: Tuple[float, float, float] = (0.0, 0.0, 0.0),
            acceleration_ned: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        message = TrajectorySetpoint()
        message.timestamp = self._now_us()
        message.position = [float(north), float(east), float(down)]
        message.velocity = [float(value) for value in velocity_ned]
        message.acceleration = [float(value) for value in acceleration_ned]
        default_yaw = (self.yaw_reference_ned
                       if self.yaw_reference_ned is not None else 0.0)
        message.yaw = float(default_yaw if yaw_ned is None else yaw_ned)
        message.yawspeed = 0.0
        self.setpoint_pub.publish(message)

    def _ensure_depot_alignment(self) -> None:
        """Anchor planned DEPOT (route_enu[0]) to PX4's initial horizontal origin once."""
        if self.depot_aligned or not self.route_enu or not self.got_position:
            return
        if self.align_depot_to_initial_position:
            depot_east, depot_north, _ = self.route_enu[0]
            init_px4_east = self.current_ned[1]
            init_px4_north = self.current_ned[0]
            self.px4_to_field_offset_east = depot_east - init_px4_east
            self.px4_to_field_offset_north = depot_north - init_px4_north
            self.get_logger().info(
                "Depot origin aligned: field depot=(%.2f, %.2f) <-> "
                "PX4 initial=(%.2f, %.2f), offset=(east=%.3f, north=%.3f) m"
                % (
                    depot_east,
                    depot_north,
                    init_px4_east,
                    init_px4_north,
                    self.px4_to_field_offset_east,
                    self.px4_to_field_offset_north,
                )
            )
        else:
            self.px4_to_field_offset_east = 0.0
            self.px4_to_field_offset_north = 0.0
        self.depot_aligned = True

    def _current_field_enu(self) -> Tuple[float, float, float]:
        """Convert current PX4 local NED position into aligned field ENU."""
        return (
            self.current_ned[1] + self.px4_to_field_offset_east,
            self.current_ned[0] + self.px4_to_field_offset_north,
            -self.current_ned[2],
        )

    def _publish_setpoint_enu(
            self, east: float, north: float, up: float,
            yaw_ned: float = None,
            velocity_enu: Tuple[float, float, float] = (0.0, 0.0, 0.0),
            acceleration_enu: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        # ROS/agricultural map is ENU; PX4 local position setpoints are NED
        # relative to PX4's EKF2 local origin (aligned to DEPOT when enabled).
        px4_east = east - self.px4_to_field_offset_east
        px4_north = north - self.px4_to_field_offset_north
        self._publish_setpoint_ned(
            px4_north, px4_east, -up, yaw_ned,
            (velocity_enu[1], velocity_enu[0], -velocity_enu[2]),
            (acceleration_enu[1], acceleration_enu[0], -acceleration_enu[2]))

    def _active_reference_sample(self):
        if self.settle_gate is not None and self.settle_gate.active:
            return self.settle_gate.hold_sample()
        return self.follower.sample() if self.follower else None

    def _publish_active_setpoint(self) -> None:
        if self.state in (
                MissionState.PRESTREAM,
                MissionState.WAIT_OFFBOARD,
                MissionState.TAKEOFF,
        ):
            point = self.route_enu[0]
            self._publish_setpoint_enu(*point)
        elif self.state == MissionState.MISSION:
            sample = self._active_reference_sample()
            self._publish_setpoint_enu(
                sample.east, sample.north, sample.up,
                velocity_enu=(sample.ve, sample.vn, 0.0),
                acceleration_enu=(sample.ae, sample.an, 0.0))
        else:
            self._publish_setpoint_ned(*self.current_ned)

    def _send_vehicle_command(
            self, command: int, param1: float = 0.0,
            param2: float = 0.0) -> None:
        message = VehicleCommand()
        message.timestamp = self._now_us()
        message.command = command
        message.param1 = float(param1)
        message.param2 = float(param2)
        message.target_system = 1
        message.target_component = 1
        message.source_system = 1
        message.source_component = 1
        message.from_external = True
        self.command_pub.publish(message)
        self.last_command_time_s = self._now_s()

    def _request_offboard(self) -> None:
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.get_logger().info("Offboard mode request sent")

    def _arm(self) -> None:
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        self.get_logger().info("Arm command sent")

    def _abort_to_rtl(self, reason: str) -> None:
        if self.state == MissionState.ABORT:
            return
        self.get_logger().error(f"Mission aborted: {reason}; requesting RTL")
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)
        self.state = MissionState.ABORT

    def _distance_to(self, point: RoutePoint) -> Tuple[float, float]:
        east, north, up = self._current_field_enu()
        horizontal = math.hypot(east - point[0], north - point[1])
        vertical = abs(up - point[2])
        return horizontal, vertical

    def _process_drop_decisions(self) -> None:
        if self.drop_scheduler is None:
            return
        sample = self._active_reference_sample()
        active_row_id = (
            self.route_meta[sample.target_index].row_id
            if sample.phase == "WORK" else None)
        field_east, field_north, field_up = self._current_field_enu()
        decisions = self.drop_scheduler.evaluate(
            self._now_s(), field_east, field_north, field_up,
            self.current_velocity_ned[1], self.current_velocity_ned[0],
            self.current_tilt_deg, active_row_id, sample.complete)
        for decision in decisions:
            point = decision.waypoint
            if decision.kind == "FIRE":
                command = AgriDropCommand()
                command.header.stamp = self.get_clock().now().to_msg()
                command.header.frame_id = "agri_enu"
                command.mission_id = self.mission_id
                command.target_id = point.target_id
                command.node_id = point.node_id
                command.target_x_m = point.east
                command.target_y_m = point.north
                command.release_x_m = decision.release_east
                command.release_y_m = decision.release_north
                command.release_vx_mps = decision.release_ve
                command.release_vy_mps = decision.release_vn
                command.release_altitude_m = decision.release_height
                command.predicted_impact_x_m = decision.predicted_east
                command.predicted_impact_y_m = decision.predicted_north
                command.assumed_release_delay_s = self.release_delay_s
                command.assumed_fall_time_s = decision.fall_time
                self.drop_pub.publish(command)
                self.drop_commanded_ids.add(point.target_id)
                self.get_logger().info(
                    "Drop %s commanded; predicted error %.3f m"
                    % (point.node_id, math.hypot(
                        decision.predicted_east - point.east,
                        decision.predicted_north - point.north)))
            else:
                self.drop_missed_ids.add(point.target_id)
                self.get_logger().warn(
                    f"Drop target {point.node_id} missed: {decision.reason}")
            self.drop_log_writer.writerow([
                self._now_us(), decision.kind, point.target_id, point.node_id,
                f"{point.east:.4f}", f"{point.north:.4f}",
                f"{field_east:.4f}",
                f"{field_north:.4f}",
                f"{math.hypot(*self.current_velocity_ned[:2]):.4f}",
                f"{self.current_tilt_deg:.3f}"
                if self.current_tilt_deg is not None else "",
                f"{decision.release_east:.4f}",
                f"{decision.release_north:.4f}",
                f"{decision.release_ve:.4f}", f"{decision.release_vn:.4f}",
                f"{decision.release_height:.4f}",
                f"{decision.predicted_east:.4f}",
                f"{decision.predicted_north:.4f}", "", "", "",
                decision.reason,
            ])
            self.drop_log_file.flush()

    def _drop_feedback_callback(self, feedback: AgriDropFeedback) -> None:
        if feedback.mission_id != self.mission_id:
            return
        if feedback.target_id not in self.drop_commanded_ids:
            self.get_logger().warn(
                f"Ignoring feedback for uncommanded target {feedback.target_id}")
            return
        if feedback.target_id in self.drop_feedback_ids:
            return
        self.drop_feedback_ids.add(feedback.target_id)
        self.drop_log_writer.writerow([
            self._now_us(), "FEEDBACK" if feedback.executed else "REJECTED",
            feedback.target_id, feedback.node_id,
            "", "", "", "", "", "", "", "", "", "", "", "", "",
            f"{feedback.impact_x_m:.4f}",
            f"{feedback.impact_y_m:.4f}",
            f"{feedback.target_error_m:.4f}", feedback.detail,
        ])
        self.drop_log_file.flush()

    def _advance_state_machine(self) -> None:
        now_s = self._now_s()

        if self.state == MissionState.WAIT_PATH:
            if (not self.route_enu or not self.got_position
                    or self.yaw_reference_ned is None):
                if not self.wait_message_printed:
                    self.get_logger().info("Waiting for route and PX4 local position")
                    self.wait_message_printed = True
                return
            self._ensure_depot_alignment()
            if not self.auto_start:
                if not self.manual_message_printed:
                    self.get_logger().info(
                        "Route is ready. Restart with auto_start:=true after safety checks.")
                    self.manual_message_printed = True
                return
            self.state = MissionState.PRESTREAM
            self.prestream_count = 0
            self.get_logger().info("Pre-streaming Offboard setpoints")
            return

        if self.state == MissionState.PRESTREAM:
            self.prestream_count += 1
            if self.prestream_count >= self.prestream_cycles:
                self._request_offboard()
                self.state = MissionState.WAIT_OFFBOARD
            return

        if self.state == MissionState.WAIT_OFFBOARD:
            if self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                if self.auto_arm and not self.armed:
                    self._arm()
                self.state = MissionState.TAKEOFF
                self.state_start_time_s = now_s
                return
            if now_s - self.last_command_time_s >= self.command_retry_s:
                self._request_offboard()
            return

        if self.state == MissionState.TAKEOFF:
            if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self._abort_to_rtl("PX4 left Offboard during takeoff")
                return
            if not self.armed:
                if self.auto_arm:
                    if now_s - self.last_command_time_s >= self.command_retry_s:
                        self._arm()
                elif not self.manual_message_printed:
                    self.get_logger().warn(
                        "auto_arm=false：等待人工解锁后再开始任务")
                    self.manual_message_printed = True
                if now_s - self.state_start_time_s > self.takeoff_timeout_s:
                    self._abort_to_rtl("arming/takeoff timeout")
                return

            horizontal, vertical = self._distance_to(self.route_enu[0])
            if (horizontal <= self.waypoint_tolerance_m and
                    vertical <= self.altitude_tolerance_m):
                self.waypoint_index = 1
                self.state = MissionState.MISSION
                self.last_motion_update_s = now_s
                self.get_logger().info(
                    "Takeoff/depot reached; starting %d service waypoints"
                    % max(0, len(self.route_enu) - 2))
            elif now_s - self.state_start_time_s > self.takeoff_timeout_s:
                self._abort_to_rtl("takeoff timeout")
            return

        if self.state == MissionState.MISSION:
            if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self._abort_to_rtl("PX4 left Offboard mode")
                return
            current_reference = self._active_reference_sample()
            field_east, field_north, _ = self._current_field_enu()
            tracking_error = math.hypot(
                current_reference.east - field_east,
                current_reference.north - field_north)
            if tracking_error > self.max_tracking_error_m:
                if self.tracking_violation_since_s is None:
                    self.tracking_violation_since_s = now_s
                elif now_s - self.tracking_violation_since_s > 2.0:
                    self._abort_to_rtl(
                        "trajectory tracking error above %.2f m"
                        % self.max_tracking_error_m)
                    return
            else:
                self.tracking_violation_since_s = None
            tilt_violation = (
                current_reference.phase in ("WORK", "APPROACH")
                and self.current_tilt_deg is not None
                and self.current_tilt_deg > self.work_tilt_limit_deg)
            if tilt_violation:
                if self.work_tilt_violation_since_s is None:
                    self.work_tilt_violation_since_s = now_s
                elif now_s - self.work_tilt_violation_since_s > 1.0:
                    self._abort_to_rtl(
                        "work tilt above %.1f deg"
                        % self.work_tilt_limit_deg)
                    return
            else:
                self.work_tilt_violation_since_s = None
            elapsed = now_s - self.last_motion_update_s
            self.last_motion_update_s = now_s
            if self.settle_gate is not None and self.settle_gate.active:
                outcome = self.settle_gate.update(
                    now_s, field_east, field_north,
                    self.current_velocity_ned[1],
                    self.current_velocity_ned[0],
                    self.current_tilt_deg)
                if outcome == "timeout":
                    tilt_text = (
                        f"{self.current_tilt_deg:.2f}"
                        if self.current_tilt_deg is not None else "n/a")
                    self.get_logger().warn(
                        "Work-entry settling timed out after %.2f s at "
                        "waypoint %d (cross=%+.3f m, along=%+.3f m, "
                        "v_cross=%+.3f m/s, v_along=%+.3f m/s, tilt=%s deg)"
                        % (
                            self.work_entry_settle_timeout_s,
                            self.settle_gate.target_index,
                            self.settle_gate.last_cross_error_m,
                            self.settle_gate.last_along_error_m,
                            self.settle_gate.last_cross_vel_mps,
                            self.settle_gate.last_along_vel_mps,
                            tilt_text,
                        ))
                sample = self._active_reference_sample()
            else:
                prev_leg_index = self.follower.leg_index
                prev_phase = current_reference.phase
                stop_before_work = (
                    self.settle_gate is not None and self.settle_gate.enabled)
                sample = self.follower.advance(
                    max(0.0, min(0.25, elapsed)),
                    stop_before_work=stop_before_work)
                if (stop_before_work
                        and self.follower.leg_index != prev_leg_index
                        and prev_phase != "WORK"
                        and sample.phase == "WORK"):
                    self.settle_gate.begin(
                        now_s, sample, self.follower.leg_index,
                        direction_enu=self.follower.leg_entry_tangent(
                            self.follower.leg_index))
                    self.settle_gate.update(
                        now_s, field_east, field_north,
                        self.current_velocity_ned[1],
                        self.current_velocity_ned[0],
                        self.current_tilt_deg)
                    sample = self._active_reference_sample()
            self.waypoint_index = min(sample.target_index,
                                      len(self.route_enu) - 1)
            self._process_drop_decisions()
            horizontal, vertical = self._distance_to(self.route_enu[-1])
            speed_xy = math.hypot(*self.current_velocity_ned[:2])
            if (sample.complete and horizontal <= self.waypoint_tolerance_m
                    and vertical <= self.altitude_tolerance_m
                    and speed_xy <= 0.2):
                settle_summary = ""
                if self.settle_gate is not None and self.settle_gate.enabled:
                    settle_summary = (
                        "; settles=%d (timeouts=%d, dwell=%.1f s)"
                        % (
                            self.settle_gate.total_entries,
                            self.settle_gate.timeout_count,
                            self.settle_gate.total_dwell_s,
                        ))
                self.get_logger().info(
                    "Route complete; drops commanded=%d missed=%d "
                    "feedback=%d%s; requesting land" % (
                        len(self.drop_commanded_ids),
                        len(self.drop_missed_ids),
                        len(self.drop_feedback_ids),
                        settle_summary))
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.state = MissionState.LANDING
            return

        if self.state == MissionState.LANDING:
            if self.got_position and -self.current_ned[2] < 0.15:
                if self.armed:
                    self._send_vehicle_command(
                        VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                        0.0,
                    )
                self.state = MissionState.COMPLETE
                self.get_logger().info("Mission complete and vehicle disarmed")

    def _write_log_row(self) -> None:
        reference = self._active_reference_sample()
        field_east, field_north, field_up = self._current_field_enu()
        logged_ned = [field_north, field_east, -field_up]
        self.log_writer.writerow([
            self._now_us(), self.state, self.waypoint_index,
            *[f"{value:.4f}" for value in logged_ned],
            *[f"{value:.4f}" for value in self.current_velocity_ned],
            self.nav_state, int(self.armed),
            reference.phase if self.state == MissionState.MISSION else "",
            f"{self.current_tilt_deg:.3f}"
            if self.current_tilt_deg is not None else "",
            f"{reference.north:.4f}" if reference else "",
            f"{reference.east:.4f}" if reference else "",
            f"{reference.vn:.4f}" if reference else "",
            f"{reference.ve:.4f}" if reference else "",
            f"{reference.an:.4f}" if reference else "",
            f"{reference.ae:.4f}" if reference else "",
        ])
        self.log_row_count += 1
        if self.log_row_count % 100 == 0:
            self.log_file.flush()

    def _timer_callback(self) -> None:
        if self.state not in (
                MissionState.LANDING,
                MissionState.COMPLETE,
                MissionState.ABORT,
        ) and self.got_position:
            self._publish_offboard_mode()
            if self.route_enu:
                self._publish_active_setpoint()
            else:
                self._publish_setpoint_ned(*self.current_ned)
        self._advance_state_machine()
        self._write_log_row()

    def destroy_node(self):
        """Close the flight log before destroying the ROS node."""
        if not self.log_file.closed:
            self.log_file.flush()
            self.log_file.close()
        if not self.drop_log_file.closed:
            self.drop_log_file.flush()
            self.drop_log_file.close()
        return super().destroy_node()


def main(args=None) -> None:
    """Run the Offboard tracker node."""
    rclpy.init(args=args)
    node = OffboardTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
