---
name: agri-replant-analysis
description: Analyze planning, trajectory tracking, multi-sortie execution, release decisions, and target-level outcomes from agri-replant experiment artifacts. Use for实验数据分析、统计比较、指标计算、误差分析、消融或结果表；not for drawing final publication figures.
---

# Agri Replant Analysis

Turn immutable run artifacts into traceable quantitative findings.

## Required context

Read:

- `../agri-replant-shared/references/artifact-map.md`
- `../agri-replant-shared/references/metric-dictionary.md`
- `../agri-replant-shared/references/evidence-levels.md`
- [references/statistical-units.md](references/statistical-units.md)

Use `scripts/inventory_run.py <run_dir>` for a read-only first inventory when analyzing a project run.

## Workflow

1. Identify the comparison and its independent experimental unit before computing statistics.
2. Inventory status, inputs, configuration snapshots, planning artifacts, execution logs, PX4/QGC logs, and missing files.
3. Reconstruct provenance from raw artifact to derived metric. Preserve units and coordinate frames.
4. Analyze the relevant layer: planning, execution, targeting, or system outcome. Do not mix estimates with measurements in one series without explicit labels.
5. Compare methods only under identical input, coverage requirement, vehicle/task constraints, and time accounting. If budgets differ, report the mismatch instead of ranking the methods.
6. Quantify uncertainty at the mission or sortie level as appropriate. Targets and controller samples are usually nested observations, not independent replicates.
7. Report findings, uncertainty, missing data, anomalies, alternative explanations, evidence level, and the claims the data do and do not support.

Never describe predicted impact error as measured physical placement error. Treat interrupted runs, simulated actuator feedback, and idealised fall models as explicit analysis strata.
