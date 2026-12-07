"""Run one self-contained experiment from point input to Offboard execution."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    run_dir = LaunchConfiguration("run_dir")
    input_file = LaunchConfiguration("input_file")
    output_dir = LaunchConfiguration("output_dir")
    sortie_id = LaunchConfiguration("sortie_id")
    altitude = LaunchConfiguration("flight_altitude_m")
    auto_start = LaunchConfiguration("auto_start")
    simulate_drop = LaunchConfiguration("simulate_drop")
    release_delay = LaunchConfiguration("release_delay_s")
    log_dir = LaunchConfiguration("log_dir")
    depot_x = LaunchConfiguration("depot_x_m")
    depot_y = LaunchConfiguration("depot_y_m")
    field_min_along = LaunchConfiguration("field_min_along_m")
    field_max_along = LaunchConfiguration("field_max_along_m")
    row_axis = LaunchConfiguration("row_axis")
    max_sortie_time = LaunchConfiguration("max_sortie_time_s")
    max_points = LaunchConfiguration("max_points_per_sortie")
    work_speed = LaunchConfiguration("work_speed_mps")
    transit_speed = LaunchConfiguration("transit_speed_mps")
    min_coverage = LaunchConfiguration("min_coverage")
    work_gap = LaunchConfiguration("work_gap_threshold_m")
    return LaunchDescription([
        DeclareLaunchArgument(
            "run_dir",
            description=(
                "本次实验的绝对目录；输入、规划结果、执行日志和ROS日志"
                "都应归档在该目录下"
            ),
        ),
        DeclareLaunchArgument(
            "input_file",
            default_value=PathJoinSubstitution([
                run_dir, "input", "missing_points.csv",
            ]),
        ),
        DeclareLaunchArgument(
            "output_dir",
            default_value=PathJoinSubstitution([run_dir, "planning"]),
        ),
        DeclareLaunchArgument("sortie_id", default_value="1"),
        DeclareLaunchArgument("flight_altitude_m", default_value="2.0"),
        DeclareLaunchArgument("auto_start", default_value="false"),
        DeclareLaunchArgument("simulate_drop", default_value="true"),
        DeclareLaunchArgument("release_delay_s", default_value="0.0"),
        DeclareLaunchArgument("depot_x_m", description="已测量的局部 ENU 起飞点 East (m)"),
        DeclareLaunchArgument("depot_y_m", description="已测量的局部 ENU 起飞点 North (m)"),
        DeclareLaunchArgument("row_axis", default_value="east",
                              description="作业行方向：east 或 north"),
        DeclareLaunchArgument("max_sortie_time_s", default_value="460.0",
                              description="C++ 规划器保守分架次预算 (s)"),
        DeclareLaunchArgument("max_points_per_sortie", default_value="200"),
        DeclareLaunchArgument("work_speed_mps", default_value="0.3"),
        DeclareLaunchArgument("transit_speed_mps", default_value="2.0"),
        DeclareLaunchArgument("min_coverage", default_value="0.95",
                              description="缺苗靶点最低保留比例；1.0 表示不筛选"),
        DeclareLaunchArgument("work_gap_threshold_m", default_value="0.3",
                              description="超过此行内空白距离改用转场速度 (m)"),
        DeclareLaunchArgument("field_min_along_m", description="行方向允许范围最小值 (m)"),
        DeclareLaunchArgument("field_max_along_m", description="行方向允许范围最大值 (m)"),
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
                "input_file": ParameterValue(input_file, value_type=str),
                "output_dir": ParameterValue(output_dir, value_type=str),
                "sortie_id": ParameterValue(sortie_id, value_type=int),
                "flight_altitude_m": ParameterValue(altitude, value_type=float),
                "depot_x_m": ParameterValue(depot_x, value_type=float),
                "depot_y_m": ParameterValue(depot_y, value_type=float),
                "row_axis": ParameterValue(row_axis, value_type=str),
                "max_sortie_time_s": ParameterValue(max_sortie_time, value_type=float),
                "max_points_per_sortie": ParameterValue(max_points, value_type=int),
                "work_speed_mps": ParameterValue(work_speed, value_type=float),
                "transit_speed_mps": ParameterValue(transit_speed, value_type=float),
                "min_coverage": ParameterValue(min_coverage, value_type=float),
                "work_gap_threshold_m": ParameterValue(work_gap, value_type=float),
            }],
        ),
        Node(
            package="agri_replant_bridge",
            executable="offboard_tracker",
            name="agri_replant_offboard",
            output="screen",
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare("agri_replant_bridge"), "config", "offboard_params.yaml",
                ]),
                {
                    "auto_start": ParameterValue(auto_start, value_type=bool),
                    "release_delay_s": ParameterValue(release_delay, value_type=float),
                    "log_dir": ParameterValue(log_dir, value_type=str),
                    "flyby_preserve_order": True,
                    "row_axis": ParameterValue(row_axis, value_type=str),
                    "field_min_along_m": ParameterValue(field_min_along, value_type=float),
                    "field_max_along_m": ParameterValue(field_max_along, value_type=float),
                    "work_speed_mps": ParameterValue(work_speed, value_type=float),
                    "transit_speed_mps": ParameterValue(transit_speed, value_type=float),
                    "work_gap_threshold_m": ParameterValue(work_gap, value_type=float),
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
