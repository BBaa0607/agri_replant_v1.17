"""One-click ROS 2 launch file for PX4 v1.17 + Gazebo Sim paddy scenarios.

Features:
1. Interactive terminal menu (when scenario/airframe is omitted in a TTY or
   ``interactive:=true``) OR direct non-interactive CLI arguments.
2. Automatic selection of Gazebo world, PX4 airframe, and aligned vehicle
   takeoff pose (``PX4_GZ_MODEL_POSE``) from ``config/sim_scenarios.yaml``.
3. Optional automatic launch of ``MicroXRCEAgent`` in the same terminal.
4. Prints the matching ``tools/run_experiment.sh`` command for zero-copy-error
   closed-loop flight testing.

Examples:
  # Interactive menu (pick scenario/world and airframe by number):
  ros2 launch agri_replant_sim px4_sim.launch.py

  # Direct CLI arguments (reproducible / scriptable):
  ros2 launch agri_replant_sim px4_sim.launch.py scenario:=mission02_z1 airframe:=gz_x500

  # Override world or spawn pose manually:
  ros2 launch agri_replant_sim px4_sim.launch.py scenario:=mission02_z3 airframe:=gz_x500_lidar_down
"""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import sys
from typing import Dict, List, Tuple

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import yaml


def _resolve_package_roots() -> Tuple[Path, Path]:
    """Return (share_or_pkg_dir, source_pkg_dir_for_assets)."""
    launch_file = Path(__file__).resolve()
    local_root = launch_file.parent.parent  # works both in src/ and install/share/

    # If installed via colcon without symlink, prefer workspace src/ for mutable world/models
    source_root = local_root
    if not (local_root / "agri_replant_sim" / "px4_sim_launcher.py").is_file():
        for parent in launch_file.parents:
            candidate = parent / "src" / "agri_replant_sim"
            if (candidate / "agri_replant_sim" / "px4_sim_launcher.py").is_file():
                source_root = candidate
                break

    return local_root, source_root


def _load_registry(config_path: Path) -> dict:
    return yaml.safe_load(config_path.read_text(encoding="utf-8"))


def _prompt_choice(
    title: str,
    items: List[Tuple[str, str]],
    default_id: str,
) -> str:
    """Display a numbered menu on TTY and return the selected item ID."""
    default_idx = 1
    for idx, (item_id, _) in enumerate(items, start=1):
        if item_id == default_id:
            default_idx = idx
            break

    print(f"\n================ {title} ================")
    for idx, (item_id, desc) in enumerate(items, start=1):
        mark = " [默认]" if idx == default_idx else ""
        print(f"  [{idx:2d}] {item_id:<20s} - {desc}{mark}")
    print("==========================================")

    while True:
        try:
            raw = input(f"请输入编号或名称 (直接回车选 {default_idx}:{default_id}): ").strip()
        except EOFError:
            return default_id
        if not raw:
            return default_id
        if raw.isdigit():
            num = int(raw)
            if 1 <= num <= len(items):
                return items[num - 1][0]
            print(f"无效编号 {num}，请输入 1~{len(items)}。")
            continue
        valid_ids = {item_id for item_id, _ in items}
        if raw in valid_ids:
            return raw
        print(f"未识别选项 '{raw}'，请重新输入。")


def _parse_bool(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _format_pose(pose: List[float]) -> str:
    vals = [float(v) for v in pose]
    while len(vals) < 6:
        vals.append(0.0)
    return ",".join(f"{v:g}" for v in vals[:6])


def _setup_simulation(context, *_args, **_kwargs):
    share_root, source_root = _resolve_package_roots()
    config_arg = LaunchConfiguration("scenarios_file").perform(context).strip()
    config_path = (
        Path(config_arg).expanduser().resolve()
        if config_arg
        else (share_root / "config" / "sim_scenarios.yaml")
    )
    registry = _load_registry(config_path)

    scenarios: Dict[str, dict] = registry["scenarios"]
    airframes: List[dict] = registry["airframes"]
    default_scenario = str(registry["default_scenario"])
    default_airframe = str(registry["default_airframe"])
    default_px4_dir = str(registry["default_px4_dir"])

    scenario_arg = LaunchConfiguration("scenario").perform(context).strip()
    airframe_arg = LaunchConfiguration("airframe").perform(context).strip()
    world_override = LaunchConfiguration("world").perform(context).strip()
    pose_override = LaunchConfiguration("spawn_pose").perform(context).strip()
    interactive_mode = LaunchConfiguration("interactive").perform(context).strip().lower()
    px4_dir = LaunchConfiguration("px4_dir").perform(context).strip() or default_px4_dir
    start_xrce = _parse_bool(LaunchConfiguration("start_xrce_agent").perform(context))
    xrce_port = LaunchConfiguration("xrce_port").perform(context).strip() or "8888"
    follow_vehicle = _parse_bool(LaunchConfiguration("follow_vehicle").perform(context))
    headless = _parse_bool(LaunchConfiguration("headless").perform(context))
    gz_verbose = LaunchConfiguration("gz_verbose").perform(context).strip() or "1"
    clean_stale_gz = _parse_bool(LaunchConfiguration("clean_stale_gz").perform(context))
    auto_link_px4 = _parse_bool(LaunchConfiguration("auto_link_px4").perform(context))
    render_engine = LaunchConfiguration("render_engine").perform(context).strip()
    ekf2_mag_type = LaunchConfiguration("ekf2_mag_type").perform(context).strip()
    reset_sitl_mag_cal = _parse_bool(
        LaunchConfiguration("reset_sitl_mag_cal").perform(context)
    )
    ekf2_gps_delay = LaunchConfiguration("ekf2_gps_delay").perform(context).strip()
    qgc_video_arg = LaunchConfiguration("qgc_video").perform(context).strip().lower()
    qgc_video_host = LaunchConfiguration("qgc_video_host").perform(context).strip() or "127.0.0.1"
    qgc_video_port = LaunchConfiguration("qgc_video_port").perform(context).strip() or "5600"
    qgc_video_overlay = _parse_bool(LaunchConfiguration("qgc_video_overlay").perform(context))

    is_tty = sys.stdin.isatty() and sys.stdout.isatty()
    want_prompt_scenario = (
        interactive_mode == "true"
        or (interactive_mode == "auto" and not scenario_arg and not world_override and is_tty)
    )
    want_prompt_airframe = (
        interactive_mode == "true"
        or (interactive_mode == "auto" and not airframe_arg and is_tty)
    )

    if want_prompt_scenario:
        scenario_items = [
            (
                sid,
                f"{info['label']} | world={info['world']} | 起飞点={info['depot_label']} "
                f"({info['depot_xy_m'][0]:g}, {info['depot_xy_m'][1]:g})",
            )
            for sid, info in scenarios.items()
        ]
        selected_scenario = _prompt_choice(
            "选择仿真场景与 World 模型",
            scenario_items,
            scenario_arg if scenario_arg in scenarios else default_scenario,
        )
    else:
        selected_scenario = scenario_arg or default_scenario

    if selected_scenario not in scenarios:
        valid = ", ".join(scenarios.keys())
        raise RuntimeError(
            f"未知仿真场景 scenario='{selected_scenario}'。可选场景: {valid}"
        )
    sc = scenarios[selected_scenario]

    if want_prompt_airframe:
        airframe_items = [(af["id"], af["label"]) for af in airframes]
        selected_airframe = _prompt_choice(
            "选择 PX4 无人机机架",
            airframe_items,
            airframe_arg or default_airframe,
        )
    else:
        selected_airframe = airframe_arg or default_airframe

    world_name = world_override or str(sc["world"])
    spawn_pose = pose_override or _format_pose(sc["spawn_pose"])
    depot_x, depot_y = float(sc["depot_xy_m"][0]), float(sc["depot_xy_m"][1])

    # Locate workspace root for helpful mission-launch hint
    ws_root = source_root.parent.parent if (source_root.parent.name == "src") else Path.cwd()
    launcher_script = source_root / "agri_replant_sim" / "px4_sim_launcher.py"

    if launcher_script.is_file():
        px4_cmd = [sys.executable, str(launcher_script)]
    else:
        # Installed package entry point fallback
        px4_cmd = ["ros2", "run", "agri_replant_sim", "px4_sim_launcher"]

    px4_cmd.extend([
        f"--px4-dir={px4_dir}",
        f"--pkg-root={source_root}",
        f"--world={world_name}",
        f"--airframe={selected_airframe}",
        f"--spawn-pose={spawn_pose}",
        f"--gz-verbose={gz_verbose}",
    ])
    if follow_vehicle:
        px4_cmd.append("--follow-vehicle")
    if headless:
        px4_cmd.append("--headless")
    if clean_stale_gz:
        px4_cmd.append("--clean-stale-gz")
    if auto_link_px4:
        px4_cmd.append("--auto-link-px4")
    if render_engine:
        px4_cmd.append(f"--render-engine={render_engine}")
    px4_cmd.append(f"--ekf2-mag-type={ekf2_mag_type}")
    if reset_sitl_mag_cal:
        px4_cmd.append("--reset-mag-cal")
    px4_cmd.append(f"--ekf2-gps-delay={ekf2_gps_delay}")

    actions = []

    mag_type_labels = {
        "0": "0 (AUTO - 飞行中融合 3 轴磁力计)",
        "1": "1 (HEADING - 仅 2D 磁航向)",
        "5": "5 (NONE - 全程禁用磁力计)",
        "6": "6 (INIT - 仅地面初始化航向，飞行中由 IMU+GPS 维持)",
        "": "未覆写（使用 PX4 默认/EEPROM 值）",
    }
    mag_policy_desc = mag_type_labels.get(ekf2_mag_type, f"{ekf2_mag_type} (自定义)")
    if reset_sitl_mag_cal:
        mag_policy_desc += " | 已清零 CAL_MAG0/1 偏置并关闭 AUTOCAL"
    gps_delay_desc = (
        f"{ekf2_gps_delay} ms (SITL 专用，匹配 Gazebo NavSat 零延迟；切勿用于实机)"
        if ekf2_gps_delay
        else "未覆写（使用 PX4 默认 110 ms）"
    )

    if qgc_video_arg == "auto":
        enable_qgc_video = (selected_airframe == "gz_5620") and (not headless)
    else:
        enable_qgc_video = _parse_bool(qgc_video_arg)

    video_desc = (
        f"开启 (UDP {qgc_video_host}:{qgc_video_port}, 准星叠加={'开' if qgc_video_overlay else '关'})"
        if enable_qgc_video
        else "关闭 (加 qgc_video:=true 可开启机腹对靶画面推流)"
    )

    banner_lines = [
        "",
        "========================================================================",
        "  agri_replant_sim · PX4 v1.17 + Gazebo Sim 一键仿真启动",
        "------------------------------------------------------------------------",
        f"  仿真场景 (scenario) : {selected_scenario} ({sc['label']})",
        f"  World 模型          : {world_name}.sdf",
        f"  机架 (airframe)     : {selected_airframe}",
        f"  起飞点对齐位姿      : {sc['depot_label']} -> PX4_GZ_MODEL_POSE={spawn_pose}",
        f"  EKF2 磁力计策略     : {mag_policy_desc}",
        f"  EKF2 GPS 延迟校准   : {gps_delay_desc}",
        f"  QGC 机腹视频推流    : {video_desc}",
        f"  PX4 根目录          : {px4_dir}",
        "------------------------------------------------------------------------",
    ]
    if sc.get("mission_dir"):
        mission_name = Path(sc["mission_dir"]).name
        input_flag = ""
        if sc.get("input_dir") and not str(sc["input_dir"]).endswith("/input"):
            input_flag = f" --input-dir {sc['input_dir']}"
        profile_flag = (
            " vehicle_profile:=5620"
            if selected_airframe == "gz_5620"
            else ""
        )
        recommended_gap = (
            1.74 if selected_airframe == "gz_5620" else sc["work_gap_threshold_m"]
        )
        run_tag = (
            f"5620_{selected_scenario}_001"
            if selected_airframe == "gz_5620"
            else f"sitl_{selected_scenario}_001"
        )
        banner_lines.extend([
            "  配套闭环任务指令（另开终端即可执行，起飞点已自动对齐）：",
            f"    cd {ws_root}",
            f"    python3 tools/create_experiment.py {mission_name} {run_tag}{input_flag}",
            f"    tools/run_experiment.sh {sc['mission_dir']}/runs/{run_tag} \\",
            f"      sortie_id:=1 flight_altitude_m:={sc['flight_altitude_m']:g} \\",
            f"      depot_x_m:={depot_x:g} depot_y_m:={depot_y:g} \\",
            f"      row_axis:={sc['row_axis']} field_min_along_m:={sc['field_min_along_m']:g} "
            f"field_max_along_m:={sc['field_max_along_m']:g} \\",
            f"      work_gap_threshold_m:={recommended_gap:g}{profile_flag} "
            f"simulate_drop:=true auto_start:=true",
        ])
    banner_lines.append("========================================================================")
    actions.append(LogInfo(msg="\n".join(banner_lines)))

    if start_xrce:
        xrce_bin = shutil.which("MicroXRCEAgent")
        if xrce_bin:
            actions.append(
                ExecuteProcess(
                    cmd=[xrce_bin, "udp4", "-p", xrce_port],
                    name="micro_xrce_agent",
                    output="screen",
                )
            )
        else:
            actions.append(
                LogInfo(
                    msg=(
                        "[agri_replant_sim] 提示: 未在 PATH 中找到 MicroXRCEAgent，"
                        "已跳过自动拉起；如使用 ROS 2 Offboard 请在另一终端手动启动。"
                    )
                )
            )

    actions.append(
        ExecuteProcess(
            cmd=px4_cmd,
            name="px4_gz_sitl",
            output="screen",
        )
    )

    if enable_qgc_video:
        video_script = source_root / "agri_replant_sim" / "qgc_video_bridge.py"
        if video_script.is_file():
            video_cmd = [sys.executable, str(video_script)]
        else:
            video_cmd = ["ros2", "run", "agri_replant_sim", "qgc_video_bridge"]
        video_cmd.extend([
            f"--udp-host={qgc_video_host}",
            f"--udp-port={qgc_video_port}",
        ])
        if not qgc_video_overlay:
            video_cmd.append("--no-overlay")
        actions.append(
            ExecuteProcess(
                cmd=video_cmd,
                name="qgc_video_bridge",
                output="screen",
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "scenario",
            default_value="",
            description=(
                "仿真场景名（定义在 config/sim_scenarios.yaml，如 mission02_z1~z5、"
                "mission02_paddy_z1、mission01_default、default）；留空时在终端交互选择"
            ),
        ),
        DeclareLaunchArgument(
            "airframe",
            default_value="",
            description=(
                "PX4 Gazebo 机架目标（如 gz_x500、gz_x500_lidar_down、"
                "gz_x500_mono_cam_down、gz_x500_depth）；留空时在终端交互选择"
            ),
        ),
        DeclareLaunchArgument(
            "world",
            default_value="",
            description="可选：手动覆写场景对应的 Gazebo world 名（不含 .sdf 后缀）",
        ),
        DeclareLaunchArgument(
            "spawn_pose",
            default_value="",
            description="可选：手动覆写起飞位姿 'x,y,z,roll,pitch,yaw'；留空则按场景自动对齐起飞点",
        ),
        DeclareLaunchArgument(
            "interactive",
            default_value="auto",
            description="交互菜单模式：auto（未传参时弹窗选择）/ true（强制菜单）/ false（直接用默认值）",
        ),
        DeclareLaunchArgument(
            "scenarios_file",
            default_value="",
            description="可选：自定义场景注册表 YAML 路径（默认 config/sim_scenarios.yaml）",
        ),
        DeclareLaunchArgument(
            "px4_dir",
            default_value=os.environ.get(
                "PX4_AUTOPILOT_DIR", "/home/bb88/research/PX4_Dev/PX4-Autopilot"
            ),
            description="PX4-Autopilot 源码根目录",
        ),
        DeclareLaunchArgument(
            "start_xrce_agent",
            default_value="true",
            description="是否自动同步启动 MicroXRCEAgent（udp4）",
        ),
        DeclareLaunchArgument(
            "xrce_port",
            default_value="8888",
            description="MicroXRCEAgent UDP 端口",
        ),
        DeclareLaunchArgument(
            "follow_vehicle",
            default_value="false",
            description="是否将 Gazebo 镜头锁定跟随无人机（默认 false 自由视角，传 true 开启 PX4_GZ_FOLLOW=1）",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="无头模式（不打开 Gazebo GUI 窗口）",
        ),
        DeclareLaunchArgument(
            "gz_verbose",
            default_value="1",
            description="Gazebo 日志级别（1=精简，3=详细排错）",
        ),
        DeclareLaunchArgument(
            "clean_stale_gz",
            default_value="true",
            description="启动前与退出时是否自动清理残留后台 gz sim 进程",
        ),
        DeclareLaunchArgument(
            "auto_link_px4",
            default_value="true",
            description="启动前是否自动将 world/*.sdf 与离线模型资产软链接至 PX4 目录",
        ),
        DeclareLaunchArgument(
            "render_engine",
            default_value="",
            description="可选：指定 PX4_GZ_SIM_RENDER_ENGINE（如 ogre 或 ogre2）",
        ),
        DeclareLaunchArgument(
            "ekf2_mag_type",
            default_value="6",
            description=(
                "SITL EKF2_MAG_TYPE 覆写：默认 6 (INIT，仅地面初始化航向、飞行中禁用 "
                "PX4 v1.17 Gazebo 故障磁力计融合改用 IMU+GPS)；传 0 恢复默认 AUTO，传 5 为 NONE"
            ),
        ),
        DeclareLaunchArgument(
            "reset_sitl_mag_cal",
            default_value="true",
            description="启动 SITL 时是否自动清零 CAL_MAG0/1 偏置并设 SENS_MAG_AUTOCAL=0，防止旧 EEPROM 偏置污染",
        ),
        DeclareLaunchArgument(
            "ekf2_gps_delay",
            default_value="0.0",
            description=(
                "仅限 SITL：覆写 EKF2_GPS_DELAY (ms)，默认 0.0 匹配 Gazebo Harmonic NavSat 零延迟"
                "（留空保留 PX4 默认 110 ms；严禁照搬到 CUAV X7+ Pro 实机）"
            ),
        ),
        DeclareLaunchArgument(
            "qgc_video",
            default_value="auto",
            description=(
                "是否启动机腹对靶摄像头 QGC UDP H.264 视频推流："
                "auto（gz_5620 非无头模式自动开启，headless 自动关闭）/ true / false"
            ),
        ),
        DeclareLaunchArgument(
            "qgc_video_host",
            default_value="127.0.0.1",
            description="QGC 视频流接收端 IP（默认本机 127.0.0.1）",
        ),
        DeclareLaunchArgument(
            "qgc_video_port",
            default_value="5600",
            description="QGC 视频流 UDP H.264 端口（默认 5600，匹配 QGC 默认设置）",
        ),
        DeclareLaunchArgument(
            "qgc_video_overlay",
            default_value="true",
            description="是否在机腹对靶画面中央叠加 4 cm 落点容差圈与十字准星（true / false）",
        ),
        OpaqueFunction(function=_setup_simulation),
    ])
