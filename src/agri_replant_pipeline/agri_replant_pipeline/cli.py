"""Command-line entry point for the complete offline mission pipeline."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from pathlib import Path

from .core import PipelineConfig, run_pipeline


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="缺苗点筛选、任务分组、闭合多架次规划和航线输出"
    )
    parser.add_argument("--input", required=True, type=Path, help="原始或已验证缺苗点 CSV")
    parser.add_argument("--output", required=True, type=Path, help="本次运行的结果目录")
    parser.add_argument("--cluster-method", choices=("S_DBSCAN", "P_DBSCAN"), default="S_DBSCAN")
    parser.add_argument("--coverage", type=float, default=0.95)
    parser.add_argument("--max-sortie-time", type=float, default=540.0)
    parser.add_argument("--max-sortie-distance", type=float, default=3780.0)
    parser.add_argument("--max-points-per-sortie", type=int, default=300)
    parser.add_argument("--max-task-points", type=int, default=100)
    parser.add_argument("--overwrite-empty", action="store_true", help="允许写入一个已存在但为空的结果目录")
    return parser


def main() -> int:
    args = _parser().parse_args()
    config = PipelineConfig(
        cluster_method=args.cluster_method,
        min_coverage=args.coverage,
        max_sortie_time_s=args.max_sortie_time,
        max_sortie_distance_m=args.max_sortie_distance,
        max_points_per_sortie=args.max_points_per_sortie,
        max_task_points=args.max_task_points,
    )
    summary = run_pipeline(args.input, args.output, config, overwrite=args.overwrite_empty)
    print(json.dumps(asdict(summary), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
