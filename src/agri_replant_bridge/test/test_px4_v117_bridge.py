"""Verify PX4 v1.17 message schemas, topic names and Offboard bridge gating."""

import math
from pathlib import Path

from agri_replant_bridge.mission_control import (
    MissionWaypoint,
    build_flyby_route,
)
from agri_replant_bridge.offboard_tracker_node import (
    MissionState,
    OffboardTrackerNode,
    _px4_topic,
)
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
import rclpy


def test_px4_v117_message_versions_and_topics():
    """Confirm versioned uXRCE-DDS topic names match PX4 v1.17."""
    assert getattr(VehicleLocalPosition, "MESSAGE_VERSION", 0) == 1
    assert getattr(VehicleStatus, "MESSAGE_VERSION", 0) == 1
    assert getattr(VehicleAttitude, "MESSAGE_VERSION", 0) == 0
    assert getattr(TrajectorySetpoint, "MESSAGE_VERSION", 0) == 0
    assert getattr(VehicleCommand, "MESSAGE_VERSION", 0) == 0

    assert (
        _px4_topic("/fmu/out/vehicle_local_position", VehicleLocalPosition)
        == "/fmu/out/vehicle_local_position_v1"
    )
    assert (
        _px4_topic("/fmu/out/vehicle_status", VehicleStatus)
        == "/fmu/out/vehicle_status_v1"
    )
    assert (
        _px4_topic("/fmu/out/vehicle_attitude", VehicleAttitude)
        == "/fmu/out/vehicle_attitude"
    )
    assert (
        _px4_topic("/fmu/in/offboard_control_mode", OffboardControlMode)
        == "/fmu/in/offboard_control_mode"
    )
    assert (
        _px4_topic("/fmu/in/trajectory_setpoint", TrajectorySetpoint)
        == "/fmu/in/trajectory_setpoint"
    )
    assert (
        _px4_topic("/fmu/in/vehicle_command", VehicleCommand)
        == "/fmu/in/vehicle_command"
    )

    mode_msg = OffboardControlMode()
    assert hasattr(mode_msg, "thrust_and_torque")
    assert hasattr(mode_msg, "direct_actuator")
    assert not hasattr(mode_msg, "actuator")


def test_offboard_tracker_node_px4_v117_endpoints_and_position_gating(
    tmp_path: Path,
):
    """Verify node endpoints, Offboard publishing and EKF validity gating."""
    rclpy.init()
    node = None
    try:
        log_dir = tmp_path / "execution"

        class _TestTracker(OffboardTrackerNode):
            def __init__(self):
                self._override_log_dir = str(log_dir)
                super().__init__()

            def declare_parameter(self, name, value=None, *args, **kwargs):
                if name == "log_dir":
                    value = self._override_log_dir
                return super().declare_parameter(name, value, *args, **kwargs)

        node = _TestTracker()

        assert node.offboard_pub.topic_name == "/fmu/in/offboard_control_mode"
        assert node.setpoint_pub.topic_name == "/fmu/in/trajectory_setpoint"
        assert node.command_pub.topic_name == "/fmu/in/vehicle_command"
        assert (
            node.position_sub.topic_name
            == "/fmu/out/vehicle_local_position_v1"
        )
        assert node.status_sub.topic_name == "/fmu/out/vehicle_status_v1"
        assert node.attitude_sub.topic_name == "/fmu/out/vehicle_attitude"

        # Before EKF2 locks, PX4 v1.17 publishes finite zeros with valid=False.
        invalid_pos = VehicleLocalPosition()
        invalid_pos.xy_valid = False
        invalid_pos.z_valid = False
        invalid_pos.v_xy_valid = False
        invalid_pos.v_z_valid = False
        invalid_pos.x = 0.0
        invalid_pos.y = 0.0
        invalid_pos.z = 0.0
        node._position_callback(invalid_pos)
        assert not node.got_position

        partial_pos = VehicleLocalPosition()
        partial_pos.xy_valid = True
        partial_pos.z_valid = False
        partial_pos.x = 1.0
        partial_pos.y = 2.0
        partial_pos.z = -2.0
        node._position_callback(partial_pos)
        assert not node.got_position

        valid_pos = VehicleLocalPosition()
        valid_pos.xy_valid = True
        valid_pos.z_valid = True
        valid_pos.v_xy_valid = True
        valid_pos.v_z_valid = False
        valid_pos.x = 1.5
        valid_pos.y = -0.4
        valid_pos.z = -2.0
        valid_pos.vx = 0.3
        valid_pos.vy = 0.1
        valid_pos.vz = 9.9
        node._position_callback(valid_pos)
        assert node.got_position
        assert math.isclose(node.current_ned[0], 1.5, abs_tol=1e-6)
        assert math.isclose(node.current_ned[1], -0.4, abs_tol=1e-6)
        assert math.isclose(node.current_ned[2], -2.0, abs_tol=1e-6)
        assert math.isclose(node.current_velocity_ned[0], 0.3, abs_tol=1e-6)
        assert math.isclose(node.current_velocity_ned[1], 0.1, abs_tol=1e-6)
        assert math.isclose(node.current_velocity_ned[2], 0.0, abs_tol=1e-6)

        # Exercise PX4 v1.17 publisher helpers cleanly.
        node._publish_offboard_mode()
        node._publish_setpoint_enu(0.0, 0.0, 2.0)
        node._request_offboard()
        node._arm()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_depot_alignment_maps_off_field_depot_to_px4_initial_origin(
    tmp_path: Path,
):
    """Confirm off-field DEPOT aligns to PX4 initial position with zero drift."""
    rclpy.init()
    node = None
    try:
        log_dir = tmp_path / "execution"
        published = []

        class _TestTracker(OffboardTrackerNode):
            def __init__(self):
                self._override_log_dir = str(log_dir)
                super().__init__()

            def declare_parameter(self, name, value=None, *args, **kwargs):
                if name == "log_dir":
                    value = self._override_log_dir
                return super().declare_parameter(name, value, *args, **kwargs)

            def _publish_setpoint_ned(
                self, north, east, down, yaw_ned=None,
                velocity_ned=(0.0, 0.0, 0.0),
                acceleration_ned=(0.0, 0.0, 0.0),
            ):
                published.append((north, east, down))

        node = _TestTracker()
        # Simulate Z1 scenario: UAV spawned on west concrete road (-3.5, 7.0),
        # so PX4 EKF2 locks local origin (N=0, E=0) at the spawn pad.
        node.route_enu = [(-3.5, 7.0, 2.0), (11.503, 0.0138, 2.0), (-3.5, 7.0, 2.0)]
        init_pos = VehicleLocalPosition()
        init_pos.xy_valid = True
        init_pos.z_valid = True
        init_pos.x = 0.01
        init_pos.y = -0.02
        init_pos.z = 0.0
        node._position_callback(init_pos)
        node._ensure_depot_alignment()

        assert node.depot_aligned
        # Takeoff at DEPOT should command vertical climb right above PX4 initial pad
        node._publish_setpoint_enu(-3.5, 7.0, 2.0)
        assert math.isclose(published[-1][0], 0.01, abs_tol=1e-6)
        assert math.isclose(published[-1][1], -0.02, abs_tol=1e-6)
        assert math.isclose(published[-1][2], -2.0, abs_tol=1e-6)

        # Service target setpoint must command exact relative displacement from DEPOT
        node._publish_setpoint_enu(11.503, 0.0138, 2.0)
        expected_n = (0.0138 - 7.0) + 0.01
        expected_e = (11.503 - (-3.5)) - 0.02
        assert math.isclose(published[-1][0], expected_n, abs_tol=1e-6)
        assert math.isclose(published[-1][1], expected_e, abs_tol=1e-6)

        # When PX4 reports reaching that NED coordinate, field ENU recovers target exactly
        at_target = VehicleLocalPosition()
        at_target.xy_valid = True
        at_target.z_valid = True
        at_target.x = expected_n
        at_target.y = expected_e
        at_target.z = -2.0
        node._position_callback(at_target)
        horiz, vert = node._distance_to((11.503, 0.0138, 2.0))
        assert horiz < 1e-6 and vert < 1e-6
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_work_entry_settling_gate_holds_and_prevents_premature_miss(
    tmp_path: Path,
):
    """Verify TRANSIT->WORK enters SETTLE, holds hover, and blocks early miss."""
    rclpy.init()
    node = None
    try:
        log_dir = tmp_path / "execution"
        fake_now = [100.0]

        class _TestTracker(OffboardTrackerNode):
            def __init__(self):
                self._override_log_dir = str(log_dir)
                super().__init__()

            def declare_parameter(self, name, value=None, *args, **kwargs):
                if name == "log_dir":
                    value = self._override_log_dir
                return super().declare_parameter(name, value, *args, **kwargs)

            def _now_s(self) -> float:
                return fake_now[0]

            def _now_us(self) -> int:
                return int(fake_now[0] * 1_000_000)

        node = _TestTracker()
        raw = [
            MissionWaypoint(0, "DEPOT", "depot", -1, -2.0, 0.0, 2.0),
            MissionWaypoint(1, "R1_A", "service", 1, 1.0, 1.5, 2.0),
            MissionWaypoint(2, "DEPOT", "depot", -1, -2.0, 0.0, 2.0),
        ]
        node.route_meta = build_flyby_route(
            raw, 0.1, -2.0, 2.0, preserve_order=True, work_gap_threshold=0.5)
        node.route_enu = [
            (pt.east, pt.north, pt.up) for pt in node.route_meta]
        node._prepare_route()
        node.depot_aligned = True
        node.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        node.armed = True
        node.got_position = True
        node.state = MissionState.MISSION

        # Jump follower to 0.02 s before end of TRANSIT leg 0.
        node.follower.leg_index = 0
        node.follower.leg_time = node.follower.legs[0].duration - 0.02
        node.last_motion_update_s = fake_now[0]

        # Simulate vehicle arriving at WORK_ENTRY (0.9, 1.5) with forward
        # overshoot and residual tilt/speed that would otherwise trigger a
        # premature MISSED if DropScheduler ran during braking.
        node.current_ned = [1.56, 0.96, -2.0]
        node.current_velocity_ned = [-0.08, 0.25, 0.0]
        node.current_tilt_deg = 4.5

        fake_now[0] += 0.05
        node._advance_state_machine()
        assert node.settle_gate.active
        assert node.settle_gate.anisotropic
        ref = node._active_reference_sample()
        assert ref.phase == "SETTLE"
        assert ref.ve == 0.0 and ref.vn == 0.0
        assert node.follower.leg_index == 1
        assert node.follower.leg_time == 0.0
        assert len(node.drop_missed_ids) == 0

        # Still oscillating -> remains in SETTLE, WORK clock frozen at 0.0.
        fake_now[0] += 0.05
        node._advance_state_machine()
        assert node.settle_gate.active
        assert node.follower.leg_time == 0.0
        assert len(node.drop_missed_ids) == 0

        # Vehicle settles within pos<=0.03, vel<=0.05, tilt<=2.5 for 0.20 s.
        node.current_ned = [1.51, 0.91, -2.0]
        node.current_velocity_ned = [0.01, 0.01, 0.0]
        node.current_tilt_deg = 1.0
        for _ in range(5):
            fake_now[0] += 0.05
            node._advance_state_machine()
        assert not node.settle_gate.active
        assert node.settle_gate.settled_count == 1
        assert node._active_reference_sample().phase == "WORK"
        assert len(node.drop_missed_ids) == 0

        # Next tick advances the WORK trajectory clock smoothly from 0.0.
        fake_now[0] += 0.05
        node._advance_state_machine()
        assert node.follower.leg_time > 0.0
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
