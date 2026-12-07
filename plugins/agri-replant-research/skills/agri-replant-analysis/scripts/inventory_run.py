#!/usr/bin/env python3
"""Read-only inventory of one agri-replant experiment run."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
from typing import Any


ARTIFACTS = (
    "experiment.yaml",
    "input/field.yaml",
    "input/missing_points.csv",
    "config/planner_params.yaml",
    "config/offboard_params.yaml",
    "planning/route_waypoints.csv",
    "planning/summary.csv",
    "execution/execution_route.csv",
    "execution/offboard_flight.csv",
    "execution/drop_events.csv",
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def csv_rows(path: Path) -> int | None:
    if not path.is_file():
        return None
    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.reader(handle)
        try:
            next(reader)
        except StopIteration:
            return 0
        return sum(1 for _ in reader)


def first_csv_record(path: Path) -> dict[str, str] | None:
    if not path.is_file():
        return None
    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        return next(csv.DictReader(handle), None)


def load_manifest(path: Path) -> tuple[dict[str, Any] | None, str | None]:
    if not path.is_file():
        return None, "experiment.yaml is missing"
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return None, f"experiment.yaml is not JSON-readable: {exc}"
    if not isinstance(value, dict):
        return None, "experiment.yaml root is not an object"
    return value, None


def inventory(run_dir: Path) -> dict[str, Any]:
    result: dict[str, Any] = {
        "run_dir": str(run_dir.resolve()),
        "exists": run_dir.is_dir(),
        "warnings": [],
    }
    if not run_dir.is_dir():
        result["warnings"].append("run directory does not exist")
        return result

    manifest, error = load_manifest(run_dir / "experiment.yaml")
    if error:
        result["warnings"].append(error)
    if manifest:
        result["experiment_id"] = manifest.get("experiment_id")
        result["mission_id"] = manifest.get("mission_id")
        result["status"] = manifest.get("status")
        result["launch_return_code"] = manifest.get("launch", {}).get("return_code")

    presence = {item: (run_dir / item).is_file() for item in ARTIFACTS}
    result["artifacts"] = presence
    result["missing_artifacts"] = [key for key, value in presence.items() if not value]

    row_counts = {
        item: csv_rows(run_dir / item)
        for item in ARTIFACTS
        if item.endswith(".csv")
    }
    result["csv_data_rows"] = row_counts
    result["planning_summary"] = first_csv_record(run_dir / "planning/summary.csv")

    hash_checks: list[dict[str, Any]] = []
    if manifest:
        for item in manifest.get("input_files", []):
            relative = item.get("path")
            expected = item.get("sha256")
            if not relative:
                continue
            path = run_dir / relative
            actual = sha256(path) if path.is_file() else None
            hash_checks.append(
                {
                    "path": relative,
                    "expected_sha256": expected,
                    "actual_sha256": actual,
                    "matches": bool(expected and actual == expected),
                }
            )
        status = manifest.get("status")
        if status in {"completed", "collected"} and not presence["execution/offboard_flight.csv"]:
            result["warnings"].append(
                "run status implies completion, but execution/offboard_flight.csv is missing"
            )
        if status == "interrupted":
            result["warnings"].append(
                "interrupted run: retain for diagnostics but do not treat as a successful trial"
            )
    result["input_hash_checks"] = hash_checks
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path, help="experiments/<mission>/runs/<run_id>")
    args = parser.parse_args()
    report = inventory(args.run_dir)
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))
    return 0 if report["exists"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
