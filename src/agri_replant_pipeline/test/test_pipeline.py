"""Small deterministic tests for the input-to-route algorithm pipeline."""

from __future__ import annotations

import csv
from pathlib import Path

import pytest

from agri_replant_pipeline.core import PipelineConfig, run_pipeline


def _write_input(path: Path) -> None:
    rows = [
        {
            "node_id": "P00", "scenario_id": "TEST", "seed": "1",
            "x_m": "0.2", "y_m": "0.0", "row_id": "0", "plant_id": "2",
            "is_missing": "1", "local_missing_rate": "0.1",
        },
        {
            "node_id": "P01", "scenario_id": "TEST", "seed": "1",
            "x_m": "0.3", "y_m": "0.0", "row_id": "0", "plant_id": "3",
            "is_missing": "1", "local_missing_rate": "0.1",
        },
        {
            "node_id": "P10", "scenario_id": "TEST", "seed": "1",
            "x_m": "0.2", "y_m": "0.2", "row_id": "1", "plant_id": "2",
            "is_missing": "1", "local_missing_rate": "0.1",
        },
        {
            "node_id": "P11", "scenario_id": "TEST", "seed": "1",
            "x_m": "0.3", "y_m": "0.2", "row_id": "1", "plant_id": "3",
            "is_missing": "1", "local_missing_rate": "0.1",
        },
        {
            "node_id": "HEALTHY", "scenario_id": "TEST", "seed": "1",
            "x_m": "0.4", "y_m": "0.0", "row_id": "0", "plant_id": "4",
            "is_missing": "0", "local_missing_rate": "0.0",
        },
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def test_raw_input_is_filtered_and_route_is_closed(tmp_path: Path) -> None:
    input_path = tmp_path / "input.csv"
    output_path = tmp_path / "result"
    _write_input(input_path)
    config = PipelineConfig(
        cluster_method="S_DBSCAN",
        min_samples=2,
        min_cluster_points=2,
        min_coverage=1.0,
    )
    summary = run_pipeline(input_path, output_path, config)

    assert summary.n_raw_points == 4
    assert summary.n_selected_points == 4
    assert summary.n_sorties == 1
    with (output_path / "route_waypoints.csv").open(encoding="utf-8") as handle:
        waypoints = list(csv.DictReader(handle))
    assert waypoints[0]["kind"] == "depot"
    assert waypoints[-1]["kind"] == "depot"
    assert len(waypoints) == 6


def test_invalid_input_does_not_create_partial_result(tmp_path: Path) -> None:
    input_path = tmp_path / "missing.csv"
    output_path = tmp_path / "result"
    with pytest.raises(FileNotFoundError):
        run_pipeline(input_path, output_path)
    assert not output_path.exists()
