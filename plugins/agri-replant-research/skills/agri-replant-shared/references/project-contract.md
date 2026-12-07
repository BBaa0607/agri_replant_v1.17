# Project contract

Use this file to keep every skill aligned with the actual research object.

## Research object

The project studies a UAV system for targeted operation at rice-field missing-plant locations. Its current implementation accepts validated local target points, selects a coverage-constrained subset, turns row structure into service tasks, partitions and orders closed sorties, executes time-parameterised PX4 Offboard references through ROS 2, and simulates one-shot payload release decisions.

The current system does **not** by itself validate missing-plant perception, centimetre-level field placement, a physical payload mechanism, field-coordinate registration, or agronomic recovery after treatment.

## System layers

1. **Task input** — target coordinates, field boundary, depot, coordinate frame, input uncertainty.
2. **Target processing** — validation, 95% selection policy, row segmentation, clustering, task abstraction.
3. **Mission planning** — task ordering, closed multi-sortie partitioning, distance/time/point constraints.
4. **Execution planning** — row-pass reorder, lead-in/out, time parameterisation, speed/acceleration/jerk limits.
5. **PX4 integration** — ROS 2 messages, ENU-to-NED conversion, Offboard state machine, abort/RTL logic.
6. **Targeted action** — release gate, actuator command/feedback, fall model, impact observation.
7. **Evaluation** — planning quality, tracking, mission completion, target outcome, field/agronomic outcome.

Do not skip a layer when diagnosing a result. An apparent target miss may originate in input error, coordinate registration, route geometry, tracking, trigger timing, actuation, wind drift, or impact measurement.

## Non-negotiable invariants

- `src/` contains algorithms and ROS software; `experiments/` contains immutable inputs, baselines, and run artifacts.
- A run ID is not reused or overwritten. New evidence requires a new run directory.
- Planning coordinates are local ENU metres. PX4 local position uses NED; name the conversion whenever axes or signs matter.
- `planning/route_waypoints.csv` is the optimizer output. `execution/execution_route.csv` is the route actually sent to Offboard and may be reordered into row passes. Never substitute one for the other.
- Preserve service target IDs through planning and execution. A geometric path without typed targets is insufficient evidence for targeted action.
- Estimated time, commanded reference, measured vehicle state, predicted impact, actuator feedback, and measured physical impact are different evidence objects.
- `impact_tolerance_m=0.04` is a simulation trigger threshold. It is not a demonstrated 4 cm field-accuracy result.
- `waypoint_tolerance_m=0.35` applies to depot/takeoff completion, not payload placement.
- SITL feedback does not establish a physical actuator, environmental robustness, or agronomic effectiveness.
- `auto_start=false` is the safe review default. Scientific workflow instructions never imply permission to arm or actuate hardware.

## Current source anchors

Verify these paths before relying on them:

- `README.md` — current system intent, data lineage, safety and claim boundaries.
- `src/agri_replant_pipeline/` — deterministic planning pipeline.
- `src/agri_replant_bridge/config/offboard_params.yaml` — execution and release parameters.
- `src/agri_replant_bridge/agri_replant_bridge/mission_control.py` — trajectory and release logic.
- `experiments/mission_01/` — M08 inputs, baselines, and run artifacts.
- `tools/` — run creation, execution, collection, and time-estimation tooling.

