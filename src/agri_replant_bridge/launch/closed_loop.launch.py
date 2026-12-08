"""Run one self-contained experiment from point input to Offboard execution."""

from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


_PROFILE_FILES = {
    "default": "offboard_params.yaml",
    "x500": "offboard_params.yaml",
    "5620": "offboard_params_heavy_x13.yaml",
    "gz_5620": "offboard_params_heavy_x13.yaml",
    "heavy_x13": "offboard_params_heavy_x13.yaml",
}


def _resolve_offboard_params(profile: str) -> str:
    key = profile.strip().lower() or "default"
    if key not in _PROFILE_FILES:
        valid = ", ".join(sorted(_PROFILE_FILES))
        raise RuntimeError(
            f"未知 vehicle_profile='{profile}'，可选: {valid}")
    filename = _PROFILE_FILES[key]
    share_cfg = Path(get_package_share_directory("agri_replant_bridge")) / "config" / filename
    if share_cfg.is_file():
        return str(share_cfg)
    # Fallback to source tree if a newly added profile YAML has not yet been rebuilt
    launch_src_cfg = Path(__file__).resolve().parent.parent / "config" / filename
    if launch_src_cfg.is_file():
        return str(launch_src_cfg)
    raise FileNotFoundError(f"未找到 Offboard 参数文件: {share_cfg}")


def _load_profile_ros_params(params_path: str) -> dict:
    with open(params_path, "r", encoding="utf-8") as stream:
        raw = yaml.safe_load(stream) or {}
    return raw.get("agri_replant_offboard", {}).get("ros__parameters", {})


def _build_profile_nodes(context, *_args, **_kwargs):
    profile = LaunchConfiguration("vehicle_profile").perform(context)
    params_path = _resolve_offboard_params(profile)
    profile_params = _load_profile_ros_params(params_path)

    raw_gap = LaunchConfiguration("work_gap_threshold_m").perform(context).strip()
    if not raw_gap or raw_gap.lower() == "auto":
        resolved_gap = float(profile_params.get("work_gap_threshold_m", 0.3))
    else:
        resolved_gap = float(raw_gap)

    raw_traj = LaunchConfiguration("trajectory_profile").perform(context).strip().lower()
    if not raw_traj or raw_traj == "auto":
        resolved_traj = str(profile_params.get("trajectory_profile", "quintic")).strip().lower()
    else:
        resolved_traj = raw_traj

    work_accel = float(profile_params.get("work_accel_mps2", 0.5))
    transit_accel = float(profile_params.get("transit_accel_mps2", 2.0))
    work_jerk = float(profile_params.get("jerk_limit_mps3", 2.0))
    transit_jerk = float(profile_params.get("transit_jerk_limit_mps3", 4.0))
    work_lat_accel = float(profile_params.get("work_lateral_accel_limit_mps2", 0.0))
    work_lead = float(profile_params.get("work_lead_distance_m", 0.1))

    work_speed = float(LaunchConfiguration("work_speed_mps").perform(context))
    transit_speed = float(LaunchConfiguration("transit_speed_mps").perform(context))

    return [
        LogInfo(
            msg=(
                f"[closed_loop] vehicle_profile={profile} -> {params_path} | "
                f"planner/offboard synced dynamics: profile={resolved_traj}, "
                f"vw={work_speed:.2f} aw={work_accel:.2f} jw={work_jerk:.2f} "
                f"alat={work_lat_accel:.3f}, "
                f"vt={transit_speed:.2f} at={transit_accel:.2f} jt={transit_jerk:.2f}, "
                f"work_gap_threshold_m={resolved_gap:.2f}"
            )
        ),
        Node(
            package="agri_replant_planner",
            executable="route_planner_node",
            name="route_planner_node",
            output="screen",
            parameters=[{
                "input_file": ParameterValue(
                    LaunchConfiguration("input_file"), value_type=str),
                "output_dir": ParameterValue(
                    LaunchConfiguration("output_dir"), value_type=str),
                "sortie_id": ParameterValue(
                    LaunchConfiguration("sortie_id"), value_type=int),
                "flight_altitude_m": ParameterValue(
                    LaunchConfiguration("flight_altitude_m"), value_type=float),
                "depot_x_m": ParameterValue(
                    LaunchConfiguration("depot_x_m"), value_type=float),
                "depot_y_m": ParameterValue(
                    LaunchConfiguration("depot_y_m"), value_type=float),
                "row_axis": ParameterValue(
                    LaunchConfiguration("row_axis"), value_type=str),
                "max_sortie_time_s": ParameterValue(
                    LaunchConfiguration("max_sortie_time_s"), value_type=float),
                "max_points_per_sortie": ParameterValue(
                    LaunchConfiguration("max_points_per_sortie"), value_type=int),
                "trajectory_profile": resolved_traj,
                "work_speed_mps": work_speed,
                "transit_speed_mps": transit_speed,
                "work_accel_mps2": work_accel,
                "transit_accel_mps2": transit_accel,
                "jerk_limit_mps3": work_jerk,
                "transit_jerk_limit_mps3": transit_jerk,
                "work_lateral_accel_limit_mps2": work_lat_accel,
                "work_lead_distance_m": work_lead,
                "min_coverage": ParameterValue(
                    LaunchConfiguration("min_coverage"), value_type=float),
                "work_gap_threshold_m": resolved_gap,
            }],
        ),
        Node(
            package="agri_replant_bridge",
            executable="offboard_tracker",
            name="agri_replant_offboard",
            output="screen",
            parameters=[
                params_path,
                {
                    "auto_start": ParameterValue(
                        LaunchConfiguration("auto_start"), value_type=bool),
                    "release_delay_s": ParameterValue(
                        LaunchConfiguration("release_delay_s"), value_type=float),
                    "log_dir": ParameterValue(
                        LaunchConfiguration("log_dir"), value_type=str),
                    "flyby_preserve_order": True,
                    "row_axis": ParameterValue(
                        LaunchConfiguration("row_axis"), value_type=str),
                    "field_min_along_m": ParameterValue(
                        LaunchConfiguration("field_min_along_m"), value_type=float),
                    "field_max_along_m": ParameterValue(
                        LaunchConfiguration("field_max_along_m"), value_type=float),
                    "trajectory_profile": resolved_traj,
                    "work_speed_mps": work_speed,
                    "transit_speed_mps": transit_speed,
                    "work_gap_threshold_m": resolved_gap,
                    "align_depot_to_initial_position": ParameterValue(
                        LaunchConfiguration("align_depot_to_initial_position"),
                        value_type=bool),
                    "work_entry_settle_enabled": ParameterValue(
                        LaunchConfiguration("work_entry_settle_enabled"),
                        value_type=bool),
                },
            ],
        ),
    ]


def generate_launch_description():
    run_dir = LaunchConfiguration("run_dir")
    simulate_drop = LaunchConfiguration("simulate_drop")
    release_delay = LaunchConfiguration("release_delay_s")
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
                              description="C++ 规划器动力学一致单架次航时上限 (s)"),
        DeclareLaunchArgument("max_points_per_sortie", default_value="200"),
        DeclareLaunchArgument("work_speed_mps", default_value="0.3"),
        DeclareLaunchArgument("transit_speed_mps", default_value="2.0"),
        DeclareLaunchArgument("min_coverage", default_value="0.95",
                              description="缺苗靶点最低保留比例；1.0 表示不筛选"),
        DeclareLaunchArgument(
            "work_gap_threshold_m", default_value="auto",
            description=(
                "行内作业连续合并阈值 (m)；auto 表示按 vehicle_profile 自动取"
                "动力学临界值（5620=1.74m, x500=0.3m）"
            )),
        DeclareLaunchArgument(
            "trajectory_profile", default_value="auto",
            description=(
                "轨迹时间律：auto（5620=scurve7, x500=quintic）、"
                "quintic 或 scurve7"
            )),
        DeclareLaunchArgument("align_depot_to_initial_position", default_value="true",
                              description="是否将农田起飞点 DEPOT 自动对齐到 PX4 初始位置"),
        DeclareLaunchArgument("work_entry_settle_enabled", default_value="true",
                              description="是否在 TRANSIT->WORK 入口启用闭环稳定驻留门控"),
        DeclareLaunchArgument(
            "vehicle_profile", default_value="default",
            description=(
                "机体动力学参数档位：default (x500) 或 5620 / heavy_x13 "
                "(2.37m/85kg 好盈X13-5620重型机)"
            )),
        DeclareLaunchArgument("field_min_along_m", description="行方向允许范围最小值 (m)"),
        DeclareLaunchArgument("field_max_along_m", description="行方向允许范围最大值 (m)"),
        DeclareLaunchArgument(
            "log_dir",
            default_value=PathJoinSubstitution([run_dir, "execution"]),
        ),
        OpaqueFunction(function=_build_profile_nodes),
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
