"""Execute the imported E12 baseline while logging into one experiment run."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    run_dir = LaunchConfiguration("run_dir")
    experiment_root = LaunchConfiguration("experiment_root")
    route_file = LaunchConfiguration("route_file")
    sortie_id = LaunchConfiguration("sortie_id")
    auto_start = LaunchConfiguration("auto_start")
    flight_altitude_m = LaunchConfiguration("flight_altitude_m")
    simulate_drop = LaunchConfiguration("simulate_drop")
    release_delay = LaunchConfiguration("release_delay_s")
    log_dir = LaunchConfiguration("log_dir")

    return LaunchDescription([
        DeclareLaunchArgument(
            "run_dir",
            description="本次E12执行实验的绝对目录",
        ),
        DeclareLaunchArgument(
            "experiment_root",
            default_value=EnvironmentVariable(
                "AGRI_REPLANT_EXPERIMENT_ROOT",
                default_value="/home/bb88/research/agri_replant_ws/experiments",
            ),
        ),
        DeclareLaunchArgument(
            "route_file",
            default_value=PathJoinSubstitution([
                experiment_root,
                "mission_01",
                "baseline",
                "e12",
                "imported_windows",
                "route_waypoints.csv",
            ]),
        ),
        DeclareLaunchArgument("sortie_id", default_value="1"),
        DeclareLaunchArgument("auto_start", default_value="false"),
        DeclareLaunchArgument("flight_altitude_m", default_value="2.0"),
        DeclareLaunchArgument("simulate_drop", default_value="true"),
        DeclareLaunchArgument("release_delay_s", default_value="0.0"),
        DeclareLaunchArgument(
            "log_dir",
            default_value=PathJoinSubstitution([run_dir, "execution"]),
        ),
        Node(
            package="agri_replant_planner",
            executable="route_planner_node",
            name="route_planner_node",
            output="screen",
            parameters=[{
                "route_file": ParameterValue(route_file, value_type=str),
                "sortie_id": ParameterValue(sortie_id, value_type=int),
                "flight_altitude_m": ParameterValue(
                    flight_altitude_m, value_type=float),
            }],
        ),
        Node(
            package="agri_replant_bridge",
            executable="offboard_tracker",
            name="agri_replant_offboard",
            output="screen",
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare("agri_replant_bridge"),
                    "config",
                    "offboard_params.yaml",
                ]),
                {
                    "auto_start": ParameterValue(auto_start, value_type=bool),
                    "release_delay_s": ParameterValue(release_delay, value_type=float),
                    "log_dir": ParameterValue(log_dir, value_type=str),
                },
            ],
        ),
        Node(
            package="agri_replant_bridge",
            executable="drop_simulator",
            name="agri_replant_drop_simulator",
            output="screen",
            condition=IfCondition(simulate_drop),
            parameters=[{
                "release_delay_s": ParameterValue(release_delay, value_type=float),
            }],
        ),
    ])
