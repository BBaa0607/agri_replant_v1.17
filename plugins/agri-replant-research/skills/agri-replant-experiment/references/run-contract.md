# Reproducible run contract

## Experiment card

Define before running:

```yaml
research_question:
hypothesis:
stage: offline | sitl | hitl | field
treatment_or_method:
baseline:
independent_variables: []
controlled_variables: []
nuisance_variables: []
experimental_unit:
planned_repetitions:
primary_metric:
secondary_metrics: []
acceptance_criteria: []
stop_conditions: []
expected_artifacts: []
```

## Project-specific execution contract

- Create a new run with `tools/create_experiment.py`; do not copy results into an old run ID.
- Record scenario/mission, sortie ID, input hashes, config snapshots, launch arguments, environment, source revision or dirty-tree state, and wall-clock times.
- Keep `planning/route_waypoints.csv` unchanged after planning.
- Save the route actually sent to Offboard as `execution/execution_route.csv`.
- Save vehicle reference/measured state and action events separately.
- Collect PX4/QGC logs after writers close. Record any collection failure.
- Set final status from observable completion and artifacts. An interrupted command is `interrupted` even if partial output looks reasonable.

## Deviation log

For every deviation record time, planned value, actual value, cause, affected artifacts/metrics, and whether the trial remains valid for the primary endpoint. Post-hoc exclusions require an explicit reason and sensitivity analysis when feasible.

