#!/usr/bin/env python3
"""Record the exact launch invocation and lifecycle in experiment.yaml."""

from __future__ import annotations

import argparse
import json
import os
import platform
import socket
from datetime import datetime
from pathlib import Path


def _load(run_dir: Path) -> tuple[Path, dict]:
    manifest_path = run_dir / "experiment.yaml"
    if not manifest_path.is_file():
        raise FileNotFoundError(manifest_path)
    return manifest_path, json.loads(manifest_path.read_text(encoding="utf-8"))


def _write(path: Path, payload: dict) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


def _launch_arguments(values: list[str]) -> dict[str, object]:
    arguments: dict[str, object] = {}
    for value in values:
        if ":=" not in value:
            arguments.setdefault("extra", []).append(value)
            continue
        key, raw = value.split(":=", 1)
        lowered = raw.lower()
        if lowered in ("true", "false"):
            parsed: object = lowered == "true"
        else:
            try:
                parsed = int(raw)
            except ValueError:
                try:
                    parsed = float(raw)
                except ValueError:
                    parsed = raw
        arguments[key] = parsed
    return arguments


def main() -> int:
    parser = argparse.ArgumentParser()
    subparsers = parser.add_subparsers(dest="command", required=True)
    start = subparsers.add_parser("start")
    start.add_argument("run_dir", type=Path)
    start.add_argument("launch_arguments", nargs="*")
    end = subparsers.add_parser("end")
    end.add_argument("run_dir", type=Path)
    end.add_argument("--return-code", required=True, type=int)
    args = parser.parse_args()

    run_dir = args.run_dir.expanduser().resolve()
    manifest_path, manifest = _load(run_dir)
    now = datetime.now().astimezone().isoformat()
    if args.command == "start":
        arguments: dict[str, object] = {
            "sortie_id": 1,
            "flight_altitude_m": 2.0,
            "auto_start": False,
            "simulate_drop": True,
            "release_delay_s": 0.0,
        }
        arguments.update(_launch_arguments(args.launch_arguments))
        arguments["run_dir"] = str(run_dir)
        launch = manifest.setdefault("launch", {})
        launch["arguments"] = arguments
        launch["started_at"] = now
        manifest["status"] = "running"
        environment = {
            "recorded_at": now,
            "hostname": socket.gethostname(),
            "platform": platform.platform(),
            "python": platform.python_version(),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "0"),
        }
        _write(run_dir / "config" / "launch_arguments.yaml", arguments)
        _write(run_dir / "config" / "environment.yaml", environment)
        (run_dir / ".launch_started").touch()
    else:
        manifest.setdefault("launch", {})["return_code"] = args.return_code
        manifest["launch"]["ended_at"] = now
        manifest["status"] = (
            "finished" if args.return_code == 0 else
            "interrupted" if args.return_code == 130 else
            "failed"
        )
    _write(manifest_path, manifest)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
