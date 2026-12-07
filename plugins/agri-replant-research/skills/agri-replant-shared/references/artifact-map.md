# Artifact map and precedence

## Workspace map

```text
src/                         implementation under study
experiments/<mission>/input  task-level source data
experiments/<mission>/baseline
                             immutable reference outputs
experiments/<mission>/runs/<run_id>/
  experiment.yaml            run identity, status, launch and provenance
  input/                     frozen run input
  config/                    frozen parameters and environment
  planning/                  algorithm outputs
  execution/                 executed route and ROS-side flight/action logs
  px4/                       PX4 ULog copies
  qgc/                       telemetry log copies
  ros/                       ROS log directory
  analysis/                  derived results with method/provenance
tools/                       experiment lifecycle helpers
```

## Precedence rules

1. For what **was executed**, prefer the run manifest and run-local snapshots over current source defaults.
2. For the actual vehicle trajectory and control state, prefer PX4 ULog; use ROS-side logs to connect mission and target semantics.
3. For visit order sent to Offboard, prefer `execution/execution_route.csv`; retain `planning/route_waypoints.csv` for optimizer evaluation.
4. For task-level input, use the run-local `input/` snapshot and verify its hash against `experiment.yaml` when available.
5. For a derived result, require the source artifact, method/formula or script version, and output path. A report copied from another environment is a baseline, not current-run evidence.
6. A README documents intent and interpretation. It does not outrank raw logs, manifests, or source code when they conflict.

## Minimum artifact sets

- **Offline planning:** input snapshot, planning config, route, intermediate stages, summary, and provenance.
- **SITL execution:** offline set plus launch arguments, environment, executed route, flight-state log, target/action log, simulator/PX4 log, and final run status.
- **HITL/field:** SITL set plus hardware/firmware identity, calibration, safety checklist, environmental conditions, independent ground truth, and deviation log.

When artifacts are missing, keep the run in the analysis and label the missingness. Do not silently drop failed or interrupted trials.

