# Metric dictionary

Use explicit names, units, formula, data source, and aggregation level. Do not reuse one label for an estimate and a measurement.

## Task and planning metrics

- `selection_coverage = n_selected_targets / n_validated_targets`.
- `excluded_target_rate = n_excluded_targets / n_validated_targets`.
- `planned_distance_m`: sum of optimizer-route segment lengths in planning ENU coordinates.
- `planned_sorties`: count of closed depot-to-depot routes.
- `planned_service_targets`: unique typed service target IDs in the route.
- `planner_estimated_time_s`: time produced by the planner's stated cost model.
- `trajectory_estimated_time_s`: time produced by the current time-parameterised execution model.
- `potential_false_drop_rate`: project-specific internal proxy; report its exact numerator/denominator and never relabel it as observed agronomic damage.
- `computation_time_s` and `peak_memory`: report when comparing algorithmic efficiency; do not mix them with mission time.

## Flight and execution metrics

- `execution_distance_m`: distance along the actual executed route or measured trajectory; name which.
- `flight_duration_s`: measured from declared start/end events, not an offline estimate.
- `position_error_m`: Euclidean reference-to-measured position error in the same frame/time base.
- `cross_track_error_m`: perpendicular error to the intended leg; state interpolation and frame.
- `tracking_rmse_m`, `tracking_p95_m`, `tracking_max_m`: aggregate within a sortie, then compare across independent sorties/runs.
- `route_completion_rate`: completed required route elements / planned route elements.
- `offboard_abort_rate`: aborted sorties / attempted sorties, with reason distribution.
- `time_budget_margin_s`: allowed execution budget minus estimated or measured motion time; name which input was used.

## Targeted-action metrics

- `command_rate`: unique release commands / eligible targets.
- `simulated_feedback_rate`: simulated acknowledgements / commands; not physical actuation reliability.
- `actuation_success_rate`: independently observed physical releases / commands.
- `predicted_impact_error_m`: distance between model-predicted impact and target.
- `measured_impact_error_m`: distance between independently measured physical impact and registered target.
- `target_success_rate`: targets meeting the predeclared agronomic/placement criterion / eligible targets.
- `miss_rate`: targets explicitly recorded `MISSED` / eligible targets. Preserve reasons.

## Experimental units

- Controller samples are time-series observations nested in a sortie.
- Targets are repeated opportunities nested in a sortie and field.
- Sorties may be independent replicates only when treatment assignment and conditions justify it.
- Missions/fields/dates are the usual units for generalisation claims.

Always report the number of missions, runs, sorties, and targets so the nesting is visible.

