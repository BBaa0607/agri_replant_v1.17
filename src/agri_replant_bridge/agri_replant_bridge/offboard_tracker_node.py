#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

# 飞控消息与自定义规划消息
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus, VehicleOdometry
from agri_replant_msgs.msg import AgriBsplineTraj

import csv
import time
import os

class OffboardTrackerNode(Node):
    def __init__(self):
        super().__init__('agri_replant_bridge_node')

        # 1. PX4 必需的 Best Effort QoS 配置
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # 2. 飞控指令发布者
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.traj_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        # 3. 飞控状态与里程计订阅者
        self.status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status', self.vehicle_status_callback, qos_profile)
        self.odom_sub = self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry', self.vehicle_odometry_callback, qos_profile)

        # 4. 算法规划轨迹订阅者（可靠通信）
        self.traj_sub = self.create_subscription(
            AgriBsplineTraj, '/agri_replant/planned_traj', self.traj_callback, 10)

        # 内部状态变量
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = 1
        self.current_pos = [0.0, 0.0, 0.0]
        self.current_vel = [0.0, 0.0, 0.0]

        # 5. 初始化日志记录器
        log_dir = os.path.expanduser('~/agri_replant_ws/src/agri_replant_bridge/log')
        os.makedirs(log_dir, exist_ok=True)
        log_file = os.path.join(log_dir, f'flight_log_{time.strftime("%Y%m%d_%H%M%S")}.csv')
        self.csv_file = open(log_file, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['timestamp_ms', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'nav_state'])

        # 6. 心跳与控制循环（30Hz）
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)
        self.get_logger().info("Agri-Replant Bridge & Flight Logger Initialized.")

    def vehicle_status_callback(self, msg: VehicleStatus):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def vehicle_odometry_callback(self, msg: VehicleOdometry):
        self.current_pos = [msg.position[0], msg.position[1], msg.position[2]]
        self.current_vel = [msg.velocity[0], msg.velocity[1], msg.velocity[2]]

    def traj_callback(self, msg: AgriBsplineTraj):
        self.get_logger().info(f"Received new B-spline trajectory, order: {msg.order}")
        # 在此处解析控制点或评估轨迹函数

    def timer_callback(self):
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        # A. 持续广播 Offboard 激活心跳（必须在切入 Offboard 前持续发送）
        mode_msg = OffboardControlMode()
        mode_msg.timestamp = now_us
        mode_msg.position = True
        mode_msg.velocity = False
        mode_msg.acceleration = False
        self.offboard_mode_pub.publish(mode_msg)

        # B. 发布 TrajectorySetpoint 目标点（示例：NED 坐标系高度 -2.0 米悬停）
        setpoint = TrajectorySetpoint()
        setpoint.timestamp = now_us
        setpoint.position = [0.0, 0.0, -2.0]  # NED: 负值代表上升
        setpoint.yaw = 0.0
        self.traj_setpoint_pub.publish(setpoint)

        # C. 记录实时遥测数据
        self.csv_writer.writerow([
            now_us // 1000,
            f"{self.current_pos[0]:.3f}", f"{self.current_pos[1]:.3f}", f"{self.current_pos[2]:.3f}",
            f"{self.current_vel[0]:.3f}", f"{self.current_vel[1]:.3f}", f"{self.current_vel[2]:.3f}",
            self.nav_state
        ])

    def destroy_node(self):
        if not self.csv_file.closed:
            self.csv_file.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = OffboardTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()