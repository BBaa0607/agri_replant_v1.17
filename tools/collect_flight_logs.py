#!/usr/bin/env python3
"""Copy PX4/QGC logs into one completed experiment without removing originals."""

from __future__ import annotations

import argparse
import json
import os
import shutil
from datetime import datetime
from pathlib import Path


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="将本次飞行的PX4 ULog和QGC TLog复制到实验目录")
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--px4-log", type=Path, help="明确指定一个.ulg文件")
    parser.add_argument("--qgc-log", type=Path, help="明确指定一个.tlog文件")
    parser.add_argument(
        "--px4-log-root",
        type=Path,
        default=Path(os.environ.get(
            "PX4_LOG_ROOT",
            "~/research/PX4_Dev/PX4-Autopilot/build/px4_sitl_default/rootfs/log",
        )).expanduser(),
    )
    parser.add_argument(
        "--qgc-log-root",
        type=Path,
        default=Path("~/文档/QGroundControl/Telemetry").expanduser(),
    )
    parser.add_argument("--overwrite", action="store_true")
    return parser


def _latest_after(root: Path, suffix: str, cutoff: float) -> Path | None:
    if not root.is_dir():
        return None
    candidates = [
        path for path in root.rglob(f"*{suffix}")
        if path.is_file() and path.stat().st_mtime >= cutoff
    ]
    return max(candidates, key=lambda path: path.stat().st_mtime) if candidates else None


def _copy(source: Path | None, destination: Path, overwrite: bool) -> bool:
    if source is None:
        return False
    source = source.expanduser().resolve()
    if not source.is_file():
        raise FileNotFoundError(source)
    if destination.exists() and not overwrite:
        raise FileExistsError(
            f"目标已存在，拒绝覆盖: {destination}\n"
            "确认后可添加 --overwrite。")
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)
    return True


def main() -> int:
    args = _parser().parse_args()
    run_dir = args.run_dir.expanduser().resolve()
    manifest_path = run_dir / "experiment.yaml"
    if not manifest_path.is_file():
        raise FileNotFoundError(f"不是标准实验目录，缺少: {manifest_path}")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    created = datetime.fromisoformat(manifest["created_at"]).timestamp()
    marker = run_dir / ".launch_started"
    cutoff = max(created, marker.stat().st_mtime if marker.exists() else created) - 120.0

    px4_source = args.px4_log or _latest_after(
        args.px4_log_root.expanduser(), ".ulg", cutoff)
    qgc_source = args.qgc_log or _latest_after(
        args.qgc_log_root.expanduser(), ".tlog", cutoff)

    copied = {}
    if _copy(px4_source, run_dir / "px4" / "flight.ulg", args.overwrite):
        copied["px4_ulog"] = {
            "path": "px4/flight.ulg",
            "source": str(Path(px4_source).expanduser().resolve()),
        }
        print(f"PX4 ULog: {px4_source} -> {run_dir / 'px4/flight.ulg'}")
    else:
        print("警告：未找到本次实验时间范围内的PX4 ULog")

    if _copy(qgc_source, run_dir / "qgc" / "telemetry.tlog", args.overwrite):
        copied["qgc_tlog"] = {
            "path": "qgc/telemetry.tlog",
            "source": str(Path(qgc_source).expanduser().resolve()),
        }
        print(f"QGC TLog: {qgc_source} -> {run_dir / 'qgc/telemetry.tlog'}")
    else:
        print("提示：未找到本次实验时间范围内的QGC TLog")

    expected = {
        "planned_route": run_dir / "planning" / "route_waypoints.csv",
        "execution_route": run_dir / "execution" / "execution_route.csv",
        "offboard_flight": run_dir / "execution" / "offboard_flight.csv",
        "drop_events": run_dir / "execution" / "drop_events.csv",
    }
    for key, path in expected.items():
        if path.is_file():
            copied[key] = {"path": str(path.relative_to(run_dir))}

    manifest.setdefault("outputs", {}).update(copied)
    manifest["collected_at"] = datetime.now().astimezone().isoformat()
    manifest["status"] = "collected"
    manifest_path.write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
