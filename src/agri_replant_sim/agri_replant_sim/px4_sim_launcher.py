#!/usr/bin/env python3
"""Managed PTY launcher for PX4 SITL + Gazebo Sim from ROS 2 launch.

Why a PTY wrapper is needed:
1. Under ROS 2 ``ExecuteProcess``, stdin is not an interactive terminal by default;
   without an open PTY slave, PX4's ``pxh>`` shell may receive EOF and shut down
   immediately.
2. PX4's ``px4-rc.gzsim`` spawns ``gz sim`` in the background (``&``). Handling
   SIGINT/SIGTERM here terminates the process group and cleans up residual
   ``gz sim`` processes so subsequent launches never attach to stale worlds.
"""

from __future__ import annotations

import argparse
import errno
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import time


# Explicit PX4 SITL parameter presets per airframe so switching between the
# lightweight x500 baseline and the 2.37 m / 85 kg Hobbywing X13-5620 heavy
# agricultural platform never leaks stale values through parameters.bson.
X500_BASE_PX4_PARAMS: dict[str, str] = {
    "CA_ROTOR0_PX": "0.13",
    "CA_ROTOR0_PY": "0.22",
    "CA_ROTOR0_KM": "0.05",
    "CA_ROTOR1_PX": "-0.13",
    "CA_ROTOR1_PY": "-0.20",
    "CA_ROTOR1_KM": "0.05",
    "CA_ROTOR2_PX": "0.13",
    "CA_ROTOR2_PY": "-0.22",
    "CA_ROTOR2_KM": "-0.05",
    "CA_ROTOR3_PX": "-0.13",
    "CA_ROTOR3_PY": "0.20",
    "CA_ROTOR3_KM": "-0.05",
    "MPC_THR_HOVER": "0.60",
    "MPC_TILTMAX_AIR": "45.0",
    "MPC_ACC_HOR": "3.0",
    "MPC_ACC_HOR_MAX": "5.0",
    "MPC_JERK_AUTO": "4.0",
    "MPC_JERK_MAX": "8.0",
    "MPC_XY_CRUISE": "5.0",
    "MPC_XY_P": "0.95",
    "IMU_GYRO_CUTOFF": "40.0",
    "MC_ROLL_P": "4.0",
    "MC_PITCH_P": "4.0",
    "MC_YAW_P": "2.8",
    "MC_ROLLRATE_P": "0.15",
    "MC_ROLLRATE_I": "0.20",
    "MC_ROLLRATE_D": "0.003",
    "MC_PITCHRATE_P": "0.15",
    "MC_PITCHRATE_I": "0.20",
    "MC_PITCHRATE_D": "0.003",
    "MC_YAWRATE_P": "0.20",
    "MC_YAWRATE_I": "0.10",
    "BAT1_N_CELLS": "4",
}

# Real-hardware-referenced parameters for the 2.37 m / 18S Hobbywing X13-5620
# platform (CUAV X7+ Pro / PX4 v1.17.0, 85 kg replanting working AUW).
# Note: in SITL navsat & imu sit at base_link (0,0,0), so lever-arm params
# stay zero here; on real CUAV X7+ Pro fill EKF2_GPS_POS_X=+0.27 & IMU_POS_X.
HEAVY_X13_PX4_PARAMS: dict[str, str] = {
    "CA_ROTOR0_PX": "0.785",
    "CA_ROTOR0_PY": "0.885",
    "CA_ROTOR0_KM": "0.05",
    "CA_ROTOR1_PX": "-0.785",
    "CA_ROTOR1_PY": "-0.885",
    "CA_ROTOR1_KM": "0.05",
    "CA_ROTOR2_PX": "0.785",
    "CA_ROTOR2_PY": "-0.885",
    "CA_ROTOR2_KM": "-0.05",
    "CA_ROTOR3_PX": "-0.785",
    "CA_ROTOR3_PY": "0.885",
    "CA_ROTOR3_KM": "-0.05",
    "MPC_THR_HOVER": "0.54",
    "MPC_TILTMAX_AIR": "20.0",
    "MPC_ACC_HOR": "1.2",
    "MPC_ACC_HOR_MAX": "1.8",
    "MPC_JERK_AUTO": "1.5",
    "MPC_JERK_MAX": "3.0",
    "MPC_XY_CRUISE": "2.5",
    "MPC_XY_P": "0.85",
    "IMU_GYRO_CUTOFF": "25.0",
    "MC_ROLL_P": "3.5",
    "MC_PITCH_P": "3.5",
    "MC_YAW_P": "2.0",
    "MC_ROLLRATE_P": "0.14",
    "MC_ROLLRATE_I": "0.15",
    "MC_ROLLRATE_D": "0.004",
    "MC_PITCHRATE_P": "0.14",
    "MC_PITCHRATE_I": "0.15",
    "MC_PITCHRATE_D": "0.004",
    "MC_YAWRATE_P": "0.35",
    "MC_YAWRATE_I": "0.10",
    "BAT1_N_CELLS": "18",
    "BAT1_CAPACITY": "30000",
    "MC_BAT_SCALE_EN": "1",
}

CUSTOM_GZ_AIRFRAMES: dict[str, dict[str, object]] = {
    "gz_5620": {
        "sys_autostart": "4001",
        "sim_model": "gz_5620",
        "px4_params": HEAVY_X13_PX4_PARAMS,
    },
}


def sync_assets_to_px4(pkg_root: Path, px4_dir: Path) -> None:
    """Symlink agri_replant_sim worlds and models into PX4-Autopilot."""
    px4_worlds = px4_dir / "Tools" / "simulation" / "gz" / "worlds"
    px4_models = px4_dir / "Tools" / "simulation" / "gz" / "models"
    if not px4_worlds.is_dir() or not px4_models.is_dir():
        raise FileNotFoundError(
            f"未找到 PX4 Gazebo 目录: {px4_worlds} 或 {px4_models}，"
            f"请检查 px4_dir={px4_dir}"
        )

    world_dir = pkg_root / "world"
    if world_dir.is_dir():
        for sdf in sorted(world_dir.glob("*.sdf")):
            target = px4_worlds / sdf.name
            if target.is_symlink() or target.exists():
                if target.is_symlink() and target.resolve() == sdf.resolve():
                    continue
                target.unlink()
            target.symlink_to(sdf)

    models_root = pkg_root / "models"
    if models_root.is_dir():
        for model_dir in sorted(models_root.iterdir()):
            if not model_dir.is_dir():
                continue
            target = px4_models / model_dir.name
            if target.is_symlink() or target.exists():
                if target.is_symlink() and target.resolve() == model_dir.resolve():
                    continue
                if target.is_symlink():
                    target.unlink()
                else:
                    # Keep existing real directory untouched if user copied manually
                    continue
            target.symlink_to(model_dir)


def kill_stale_gz() -> None:
    """Stop lingering gz sim processes (SIGTERM -> SIGKILL fallback) and stale PX4 sockets."""
    subprocess.run(
        ["pkill", "-TERM", "-f", "gz sim"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    deadline = time.monotonic() + 1.5
    while time.monotonic() < deadline:
        res = subprocess.run(
            ["pgrep", "-f", "gz sim"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        if res.returncode != 0:
            break
        time.sleep(0.1)
    else:
        # Heavy agricultural worlds may stall on SIGTERM; force-clean so the next scenario opens.
        subprocess.run(
            ["pkill", "-KILL", "-f", "gz sim"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        time.sleep(0.2)
    # Remove orphaned PX4 Unix socket if no px4 binary is currently running.
    px4_alive = subprocess.run(
        ["pgrep", "-x", "px4"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    if px4_alive.returncode != 0:
        for sock in Path("/tmp").glob("px4-sock-*"):
            try:
                sock.unlink()
            except OSError:
                pass


def run_px4_with_pty(cmd: list[str], cwd: Path, env: dict[str, str], clean_on_exit: bool) -> int:
    """Spawn PX4 SITL attached to an open PTY and forward output cleanly."""
    master_fd, slave_fd = pty.openpty()
    proc: subprocess.Popen[bytes] | None = None
    stopping = False

    def _terminate_tree() -> None:
        nonlocal stopping
        if stopping:
            return
        stopping = True
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            except ProcessLookupError:
                pass
            deadline = time.monotonic() + 3.0
            while proc.poll() is None and time.monotonic() < deadline:
                time.sleep(0.1)
            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
                time.sleep(0.5)
            if proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        if clean_on_exit:
            kill_stale_gz()

    def _signal_handler(signum: int, _frame: object) -> None:
        sys.stdout.write(f"\n[px4_sim_launcher] 收到退出信号 ({signum})，正在清理 PX4 与 Gazebo...\n")
        sys.stdout.flush()
        _terminate_tree()

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    try:
        proc = subprocess.Popen(
            cmd,
            cwd=str(cwd),
            env=env,
            stdin=slave_fd,
            stdout=slave_fd,
            stderr=slave_fd,
            start_new_session=True,
            close_fds=True,
        )
    finally:
        os.close(slave_fd)

    try:
        while True:
            rlist, _, _ = select.select([master_fd], [], [], 0.2)
            if master_fd in rlist:
                try:
                    chunk = os.read(master_fd, 4096)
                except OSError as exc:
                    if exc.errno == errno.EIO:
                        break
                    raise
                if not chunk:
                    break
                sys.stdout.buffer.write(chunk)
                sys.stdout.buffer.flush()
            if proc.poll() is not None:
                # Drain any remaining bytes from PTY
                while True:
                    r_rem, _, _ = select.select([master_fd], [], [], 0.05)
                    if master_fd not in r_rem:
                        break
                    try:
                        chunk = os.read(master_fd, 4096)
                    except OSError:
                        break
                    if not chunk:
                        break
                    sys.stdout.buffer.write(chunk)
                    sys.stdout.buffer.flush()
                break
    finally:
        try:
            os.close(master_fd)
        except OSError:
            pass
        _terminate_tree()

    return 0 if stopping else (proc.returncode or 0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", type=Path, required=True)
    parser.add_argument("--pkg-root", type=Path, required=True)
    parser.add_argument("--world", required=True)
    parser.add_argument("--airframe", required=True)
    parser.add_argument("--spawn-pose", required=True)
    parser.add_argument("--follow-vehicle", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--gz-verbose", default="1")
    parser.add_argument("--clean-stale-gz", action="store_true")
    parser.add_argument("--auto-link-px4", action="store_true")
    parser.add_argument("--render-engine", default="")
    parser.add_argument(
        "--ekf2-mag-type",
        default="6",
        help="PX4 EKF2_MAG_TYPE override (6=INIT recommended for PX4 v1.17 gz_x500; empty=do not override)",
    )
    parser.add_argument(
        "--reset-mag-cal",
        action="store_true",
        help="Disable SENS_MAG_AUTOCAL and zero CAL_MAG0/1 offsets via PX4_PARAM_* to avoid stale SITL EEPROM bias",
    )
    parser.add_argument(
        "--ekf2-gps-delay",
        default="0.0",
        help=(
            "SITL-ONLY PX4 EKF2_GPS_DELAY override in ms (default 0.0 matches zero-latency "
            "Gazebo Harmonic NavSat; empty=keep PX4 default 110ms. NEVER set 0 on real CUAV hardware!)"
        ),
    )
    args = parser.parse_args()

    px4_dir = args.px4_dir.expanduser().resolve()
    pkg_root = args.pkg_root.expanduser().resolve()

    if not px4_dir.is_dir():
        sys.stderr.write(f"[px4_sim_launcher] 错误: PX4 目录不存在: {px4_dir}\n")
        return 1

    if args.auto_link_px4:
        sync_assets_to_px4(pkg_root, px4_dir)

    if args.clean_stale_gz:
        kill_stale_gz()

    env = os.environ.copy()
    env["PX4_GZ_WORLD"] = args.world
    env["PX4_GZ_MODEL_POSE"] = args.spawn_pose
    env["GZ_VERBOSE"] = str(args.gz_verbose)
    if args.follow_vehicle:
        env["PX4_GZ_FOLLOW"] = "1"
    else:
        env.pop("PX4_GZ_FOLLOW", None)
    if args.headless:
        env["HEADLESS"] = "1"
    else:
        env.pop("HEADLESS", None)
    if args.render_engine:
        env["PX4_GZ_SIM_RENDER_ENGINE"] = args.render_engine

    # PX4 v1.17.0 + Gazebo Harmonic legacy magnetometer has a 90 deg roll/pitch
    # axis mismatch when tilting in flight. Using EKF2_MAG_TYPE=6 (INIT) keeps
    # clean ground heading initialization while disabling corrupted in-flight
    # mag fusion (heading is maintained cleanly by gyro + GPS velocity).
    ekf2_mag_type = str(args.ekf2_mag_type).strip()
    if ekf2_mag_type:
        env["PX4_PARAM_EKF2_MAG_TYPE"] = ekf2_mag_type
    if args.reset_mag_cal:
        env["PX4_PARAM_SENS_MAG_AUTOCAL"] = "0"
        for idx in (0, 1):
            for axis in ("XOFF", "YOFF", "ZOFF"):
                env[f"PX4_PARAM_CAL_MAG{idx}_{axis}"] = "0.0"

    # SITL-ONLY calibration: Gazebo Harmonic NavSat publishes instantaneous
    # (~0 ms) GPS pos/vel, while PX4's default EKF2_GPS_DELAY=110 ms assumes
    # a hardware u-blox receiver. That 110 ms mismatch introduces a +110 ms*v
    # EKF-vs-GT lead and a ~0.36 deg fake pitch / 10-17 cm braking drift.
    # WARNING: NEVER copy EKF2_GPS_DELAY=0 to the real CUAV X7+ Pro aircraft;
    # calibrate real hardware to the actual GNSS/RTK receiver latency (50-110 ms).
    ekf2_gps_delay = str(args.ekf2_gps_delay).strip()
    if ekf2_gps_delay:
        env["PX4_PARAM_EKF2_GPS_DELAY"] = ekf2_gps_delay

    # Ensure custom local models/worlds are also visible in GZ_SIM_RESOURCE_PATH
    extra_paths = [
        str(pkg_root / "models"),
        str(pkg_root / "world"),
    ]
    current_res = env.get("GZ_SIM_RESOURCE_PATH", "")
    parts = [p for p in current_res.split(":") if p]
    for path in extra_paths:
        if os.path.isdir(path) and path not in parts:
            parts.append(path)
    env["GZ_SIM_RESOURCE_PATH"] = ":".join(parts)

    custom_spec = CUSTOM_GZ_AIRFRAMES.get(args.airframe)
    if custom_spec is not None:
        px4_bin = px4_dir / "build" / "px4_sitl_default" / "bin" / "px4"
        gz_bridge_cwd = (
            px4_dir / "build" / "px4_sitl_default"
            / "src" / "modules" / "simulation" / "gz_bridge"
        )
        if not px4_bin.is_file():
            sys.stderr.write(
                f"[px4_sim_launcher] 错误: 未找到已编译的 PX4 SITL 可执行文件: {px4_bin}\n"
                f"请先在 {px4_dir} 中运行一次 make px4_sitl gz_x500 完成编译。\n"
            )
            return 1
        env["PX4_SYS_AUTOSTART"] = str(custom_spec["sys_autostart"])
        env["PX4_SIM_MODEL"] = str(custom_spec["sim_model"])
        env["GZ_IP"] = env.get("GZ_IP", "127.0.0.1")
        for key, val in dict(custom_spec["px4_params"]).items():
            env.setdefault(f"PX4_PARAM_{key}", str(val))
        cmd = [str(px4_bin)]
        launch_cwd = gz_bridge_cwd if gz_bridge_cwd.is_dir() else px4_dir
    else:
        if args.airframe.startswith("gz_x500"):
            for key, val in X500_BASE_PX4_PARAMS.items():
                env.setdefault(f"PX4_PARAM_{key}", val)
        cmd = ["make", "px4_sitl", args.airframe]
        launch_cwd = px4_dir

    return run_px4_with_pty(cmd, cwd=launch_cwd, env=env, clean_on_exit=args.clean_stale_gz)


if __name__ == "__main__":
    raise SystemExit(main())
