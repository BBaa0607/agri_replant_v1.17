"""ROS 2 node that runs the full algorithm pipeline and publishes one sortie."""

from __future__ import annotations

import csv
import math
from pathlib import Path

import rclpy
from agri_replant_msgs.msg import AgriReplantTarget, AgriTargets
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from .core import PipelineConfig, run_pipeline


class MissionPipelineNode(Node):
    """Generate a route from point input, then publish it as a latched ROS path."""

    def __init__(self) -> None:
        super().__init__("mission_pipeline_node")
        self.declare_parameter("input_file", "")
        self.declare_parameter("output_dir", "")
        self.declare_parameter("sortie_id", 1)
        self.declare_parameter("flight_altitude_m", 2.0)
        self.declare_parameter("frame_id", "agri_enu")
        self.declare_parameter("publish_period_s", 1.0)
        self.declare_parameter("cluster_method", "S_DBSCAN")
        self.declare_parameter("coverage", 0.95)

        input_file = str(self.get_parameter("input_file").value)
        output_dir = str(self.get_parameter("output_dir").value)
        if not input_file:
            raise ValueError("input_file 参数不能为空")
        if not output_dir:
            raise ValueError("output_dir 参数不能为空")
        self.sortie_id = int(self.get_parameter("sortie_id").value)
        self.altitude = float(self.get_parameter("flight_altitude_m").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        period = float(self.get_parameter("publish_period_s").value)
        config = PipelineConfig(
            cluster_method=str(self.get_parameter("cluster_method").value),
            min_coverage=float(self.get_parameter("coverage").value),
        )
        if self.altitude <= 0.0 or period <= 0.0:
            raise ValueError("flight_altitude_m 和 publish_period_s 必须大于 0")

        result_path = Path(output_dir)
        # The experiment creator prepares an empty planning directory.  A
        # non-empty directory is still rejected by run_pipeline so that an old
        # experiment can never be overwritten silently.
        summary = run_pipeline(
            input_file, result_path, config, overwrite=result_path.exists())
        route_file = result_path / "route_waypoints.csv"
        self.route = self._read_sortie(route_file, self.sortie_id)
        if len(self.route) < 2:
            raise ValueError(f"sortie_id={self.sortie_id} 没有至少两个航点")
        self.get_logger().info(
            f"pipeline complete: input={input_file} output={result_path} "
            f"selected={summary.n_selected_points} sorties={summary.n_sorties} "
            f"distance={summary.total_distance_m:.2f} m"
        )

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.path_pub = self.create_publisher(RosPath, "/agri_replant/planned_path", qos)
        self.target_pub = self.create_publisher(AgriTargets, "/agri_replant/targets", qos)
        self.timer = self.create_timer(period, self._publish)
        self._publish()

    @staticmethod
    def _read_sortie(path: Path, sortie_id: int) -> list[dict[str, str]]:
        rows: list[dict[str, str]] = []
        with path.open("r", encoding="utf-8-sig", newline="") as handle:
            rows = [row for row in csv.DictReader(handle) if int(row["sortie_id"]) == sortie_id]
        rows.sort(key=lambda row: int(row["sequence"]))
        return rows

    def _publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        path = RosPath()
        path.header.stamp = stamp
        path.header.frame_id = self.frame_id
        targets = AgriTargets()
        targets.header = path.header
        for index, row in enumerate(self.route):
            x_m, y_m = float(row["x_m"]), float(row["y_m"])
            next_row = self.route[min(index + 1, len(self.route) - 1)]
            next_x, next_y = float(next_row["x_m"]), float(next_row["y_m"])
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x_m
            pose.pose.position.y = y_m
            pose.pose.position.z = self.altitude
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
            target = AgriReplantTarget()
            target.id = int(row["sequence"])
            target.x = x_m
            target.y = y_m
            target.z = self.altitude
            target.node_id = row["node_id"]
            target.kind = row["kind"]
            target.row_id = int(row["row_id"]) if row["row_id"] else -1
            target.yaw = (
                math.atan2(next_y - y_m, next_x - x_m)
                if index + 1 < len(self.route)
                else 0.0
            )
            targets.targets.append(target)
        self.path_pub.publish(path)
        self.target_pub.publish(targets)


def main() -> None:
    rclpy.init()
    try:
        rclpy.spin(MissionPipelineNode())
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    except (RuntimeError, ValueError, FileExistsError) as error:
        print(f"mission_pipeline_node failed: {error}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
