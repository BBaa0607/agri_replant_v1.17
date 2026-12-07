#!/usr/bin/env python3
"""A pure-SITL drop actuator that acknowledges one command per target."""

import math

import rclpy
from agri_replant_msgs.msg import AgriDropCommand, AgriDropFeedback
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)


class DropSimulatorNode(Node):
    """Simulate release delay, payload fall and impact feedback."""

    def __init__(self) -> None:
        super().__init__("agri_replant_drop_simulator")
        self.declare_parameter("release_delay_s", 0.0)
        self.declare_parameter("outlet_height_adjustment_m", 0.0)
        self.declare_parameter("drift_east_m", 0.0)
        self.declare_parameter("drift_north_m", 0.0)
        self.release_delay = float(self.get_parameter("release_delay_s").value)
        self.outlet_adjustment = float(
            self.get_parameter("outlet_height_adjustment_m").value)
        self.drift_east = float(self.get_parameter("drift_east_m").value)
        self.drift_north = float(self.get_parameter("drift_north_m").value)
        if self.release_delay < 0:
            raise ValueError("release_delay_s must be nonnegative")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.command_sub = self.create_subscription(
            AgriDropCommand, "/agri_replant/drop_command",
            self._command_callback, qos)
        self.feedback_pub = self.create_publisher(
            AgriDropFeedback, "/agri_replant/drop_feedback", qos)
        self.pending = []
        self.seen = set()
        self.timer = self.create_timer(0.02, self._timer_callback)
        self.get_logger().info(
            "SITL drop simulator ready; no physical actuator is driven")

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1.0e9

    def _command_callback(self, command: AgriDropCommand) -> None:
        key = (command.mission_id, command.target_id)
        if key in self.seen:
            self.get_logger().warn(
                f"Duplicate drop rejected: {command.mission_id}/{command.node_id}")
            return
        self.seen.add(key)
        height = max(0.0, command.release_altitude_m
                     + self.outlet_adjustment)
        fall_time = math.sqrt(2.0 * height / 9.80665)
        horizon = self.release_delay + fall_time
        feedback = AgriDropFeedback()
        feedback.header.frame_id = "agri_enu"
        feedback.mission_id = command.mission_id
        feedback.target_id = command.target_id
        feedback.node_id = command.node_id
        feedback.executed = True
        feedback.impact_x_m = (command.release_x_m
                               + command.release_vx_mps * fall_time
                               + self.drift_east)
        feedback.impact_y_m = (command.release_y_m
                               + command.release_vy_mps * fall_time
                               + self.drift_north)
        feedback.target_error_m = math.hypot(
            feedback.impact_x_m - command.target_x_m,
            feedback.impact_y_m - command.target_y_m)
        feedback.detail = "SITL ideal payload model"
        self.pending.append((self._now_s() + horizon, feedback))

    def _timer_callback(self) -> None:
        now = self._now_s()
        still_pending = []
        for due_time, feedback in self.pending:
            if due_time <= now:
                feedback.header.stamp = self.get_clock().now().to_msg()
                self.feedback_pub.publish(feedback)
            else:
                still_pending.append((due_time, feedback))
        self.pending = still_pending


def main(args=None) -> None:
    """Run the SITL-only drop actuator simulator."""
    rclpy.init(args=args)
    node = DropSimulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
