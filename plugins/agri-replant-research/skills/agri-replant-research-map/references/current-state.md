# Dated current-state seed

Snapshot date: 2026-11-03. This is a seed for inspection, not authoritative truth. Verify every item against the current workspace before reporting it.

## Existing implementation/evidence

- The workspace separates software (`src/`) from experiment artifacts (`experiments/`) and provides immutable-run tooling.
- The M08 task input contains 1,800 validated target points. The current offline pipeline selects 1,710 under the 95% policy.
- The recorded Ubuntu reproduction reports 1,062 row segments, 47 clusters, 638 macro tasks, 16 planned sorties, approximately 1,488.70 m planned distance, and 7,036.30 s under the planner time model.
- A typed route is loaded into ROS 2; execution can reorder it into row passes while preserving target IDs.
- The Offboard layer generates time-parameterised position, velocity, and acceleration references and includes tracking/tilt abort logic.
- The release layer predicts impact and records `FIRE` or `MISSED`; the provided actuator is explicitly SITL-only.
- Offline all-sortie trajectory-time estimation exists, but its values are model estimates rather than flight measurements.
- Available sample SITL manifests are marked `interrupted`; inspect newer runs before concluding the current SITL status.

## High-priority evidence gaps

- Fair baseline and ablation studies under the same target coverage and execution model.
- Multiple target distributions or fields; the current documented evidence is centred on M08.
- Completed, repeated SITL runs with joined planning, execution, PX4, and target-event artifacts.
- HITL evidence for timing and interface behaviour.
- Physical payload calibration: delay, outlet geometry, actuation reliability, and independently measured impact.
- Coordinate registration and environmental effects for controlled field trials.
- Statistical replication at flight/mission/field level.
- Agronomic outcome definition beyond geometric target proximity.

## Claims that must remain narrow

- `0.04 m` is a simulated trigger tolerance, not demonstrated placement accuracy.
- `16 sorties` and planner feasibility use the planner model; the execution-time budget may reject some sorties after time parameterisation.
- Simulated drop feedback verifies software flow only.
- A single scenario cannot support general robustness.

