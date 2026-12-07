#!/usr/bin/env python3
"""Create one protected, self-contained agri-replant experiment directory."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import shutil
from datetime import datetime
from pathlib import Path


NAME_PATTERN = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _name(value: str) -> str:
    if not NAME_PATTERN.fullmatch(value):
        raise argparse.ArgumentTypeError(
            "名称只能包含字母、数字、点、下划线和连字符")
    return value


def _parser() -> argparse.ArgumentParser:
    workspace = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(
        description="建立一次从输入到飞行日志均可追溯的标准实验目录")
    parser.add_argument("mission_id", type=_name, help="任务名称，如 mission_01")
    parser.add_argument("run_id", type=_name, help="实验编号，如 20261013_sitl_001")
    parser.add_argument(
        "--experiments-root",
        type=Path,
        default=workspace / "experiments",
        help="实验根目录",
    )
    parser.add_argument(
        "--input-dir",
        type=Path,
        help="输入数据源；默认使用 experiments/<mission_id>/input",
    )
    return parser


def main() -> int:
    args = _parser().parse_args()
    workspace = Path(__file__).resolve().parents[1]
    experiments_root = args.experiments_root.expanduser().resolve()
    mission_root = experiments_root / args.mission_id
    input_source = (
        args.input_dir.expanduser().resolve()
        if args.input_dir
        else mission_root / "input"
    )
    missing_points = input_source / "missing_points.csv"
    if not missing_points.is_file():
        raise FileNotFoundError(f"缺少输入文件: {missing_points}")

    run_dir = mission_root / "runs" / args.run_id
    if run_dir.exists():
        raise FileExistsError(
            f"实验目录已经存在，拒绝覆盖: {run_dir}\n"
            "请使用新的 run_id。")

    run_dir.mkdir(parents=True)
    shutil.copytree(input_source, run_dir / "input")
    for name in ("config", "planning", "execution", "px4", "qgc", "ros", "analysis"):
        (run_dir / name).mkdir()

    config_sources = {
        "offboard_params.yaml": (
            workspace / "src/agri_replant_bridge/config/offboard_params.yaml"),
        "planner_params.yaml": (
            workspace / "src/agri_replant_planner/config/planner_params.yaml"),
    }
    copied_config: list[str] = []
    for destination_name, source in config_sources.items():
        if source.is_file():
            shutil.copy2(source, run_dir / "config" / destination_name)
            copied_config.append(f"config/{destination_name}")

    input_files = []
    for path in sorted((run_dir / "input").rglob("*")):
        if path.is_file():
            input_files.append({
                "path": str(path.relative_to(run_dir)),
                "sha256": _sha256(path),
                "size_bytes": path.stat().st_size,
            })

    manifest = {
        "schema_version": 1,
        "experiment_id": args.run_id,
        "mission_id": args.mission_id,
        "created_at": datetime.now().astimezone().isoformat(),
        "status": "created",
        "workspace_root": str(workspace),
        "input_files": input_files,
        "config_snapshots": copied_config,
        "paths": {
            "input": "input",
            "planning": "planning",
            "execution": "execution",
            "px4": "px4",
            "qgc": "qgc",
            "ros": "ros",
            "analysis": "analysis",
        },
        "launch": {
            "file": "agri_replant_bridge closed_loop.launch.py",
            "run_dir": str(run_dir),
            "auto_start": False,
            "simulate_drop": True,
        },
        "outputs": {},
    }
    (run_dir / "experiment.yaml").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(run_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
