from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    route_file = LaunchConfiguration("route_file")
    sortie_id = LaunchConfiguration("sortie_id")
    flight_altitude_m = LaunchConfiguration("flight_altitude_m")
    return LaunchDescription([
        DeclareLaunchArgument(
            "route_file",
            description="experiments目录下需要发布的route_waypoints.csv绝对路径",
        ),
        DeclareLaunchArgument("sortie_id", default_value="1"),
        DeclareLaunchArgument("flight_altitude_m", default_value="2.0"),
        Node(
            package="agri_replant_planner",
            executable="route_planner_node",
            name="route_planner_node",
            output="screen",
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare("agri_replant_planner"),
                    "config",
                    "planner_params.yaml",
                ]),
                {
                    "route_file": ParameterValue(route_file, value_type=str),
                    "sortie_id": ParameterValue(sortie_id, value_type=int),
                    "flight_altitude_m": ParameterValue(
                        flight_altitude_m, value_type=float),
                },
            ],
        ),
    ])
