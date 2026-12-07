"""Verify PX4 v1.17 message schemas, topic names and Offboard bridge gating."""

import math
from pathlib import Path

from agri_replant_bridge.offboard_tracker_node import (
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
