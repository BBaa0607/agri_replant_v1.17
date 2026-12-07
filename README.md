# agri_replant_ws

ROS 2 Humble workspace for the complete missing-point-to-PX4 Offboard mission.
Algorithm and ROS source code lives in `src/`; all experiment input and output
lives in `experiments/`.

## Workspace boundary

```text
src/          algorithms, ROS messages, nodes and launch files
experiments/  task input, baselines and self-contained flight runs
tools/        experiment creation, launch and log collection
build/        colcon intermediate output
install/      installed ROS workspace
log/          colcon build/test logs (not flight logs)
```

## Data lineage

`experiments/mission_01/` contains the M08 task input and the imported result
`20260927T_E12_M08_SDBSCAN` from `Claude-research-project`:

- `input/missing_points.csv`: the 1,800 validated M08 input points. The active
  C++ flight planner uses the historical 95% S_DBSCAN sparse-point selection
  rule and records every keep/exclude decision in `planning/selection.csv`;
  the Python pipeline below is retained for offline E12 comparison;
- `baseline/e12/imported_windows/`: original Windows route and provenance;
- `baseline/e12/ubuntu_reproduction/`: Ubuntu pipeline reproduction including
  every intermediate planning artifact.

The imported E12 baseline's first sortie contains 115 waypoints including
departure and return to `DEPOT`. New C++ runs produce their own sortie split.
Coordinates are local ENU metres relative to
the E12 depot at `(-0.4, 0.0)`. The planner publishes ENU; the bridge converts
`(East, North, Up)` to PX4 `(North, East, Down)`.

## Historical Python E12 baseline (offline only)

The algorithm package is intentionally independent of ROS. It writes every
intermediate stage (`selection.csv`, `row_segments.csv`, cluster assignments,
task topology, transition edges and the final `route_waypoints.csv`) into one
run directory:

```bash
python3 tools/create_experiment.py mission_01 offline_example
source install/setup.bash
ros2 run agri_replant_pipeline run_pipeline \
  --input experiments/mission_01/runs/offline_example/input/missing_points.csv \
  --output experiments/mission_01/runs/offline_example/planning \
  --cluster-method S_DBSCAN --overwrite-empty
```

The default E12 configuration produces 1,710 selected points at 95% coverage,
1,062 row segments, 638 macro tasks and 16 feasible closed sorties. The
pipeline also accepts the original Claude raw CSV format with an `is_missing`
column; rows marked false are ignored.

For a flight run, first create a protected experiment directory:

```bash
python3 tools/create_experiment.py mission_01 20261013_sitl_001
tools/run_experiment.sh \
  experiments/mission_01/runs/20261013_sitl_001 \
  sortie_id:=1 flight_altitude_m:=2.0 \
  depot_x_m:=-0.4 depot_y_m:=0.0 \
  row_axis:=east field_min_along_m:=-0.4 field_max_along_m:=30.0 \
  simulate_drop:=true auto_start:=false
```

The single `run_dir` determines all paths: the input snapshot is read from
`input/`, planning artifacts go to `planning/`, structured Offboard logs go to
`execution/`, and ROS logs go to `ros/`. Existing non-empty run directories
are rejected instead of being overwritten.

`closed_loop.launch.py` now calls the C++ `route_planner_node` directly. It
reads the run's point CSV, selects far isolated noise points under the 95%
coverage floor, orders the retained targets by row-aware TSP, splits closed
sorties and writes `planning/route_waypoints.csv`. The Python E12 pipeline is
not on this flight path. Depot and field limits must be passed explicitly;
`mission_02` cannot use the M08 values shown above. A rerun must use a fresh
run directory because existing planning results are never overwritten.
In `mission_01`, gaps over 0.3 m between retained targets are flown as transit,
not as slow work passes. With the default 95% coverage and 460 s planning
budget, the C++ run creates 16 new sorties; this is not the imported E12 route.
The current `BSplineOptimizer` is not used for execution: its output does not
retain exact service-target IDs/positions. Python's `RouteFollower` only turns
the C++ ordered route into time-based Offboard setpoints and drop decisions.

`auto_start:=false` is the safe default. The C++ planner publishes
`/agri_replant/targets` with point ID, `kind` and row ID for execution, plus
`/agri_replant/planned_path` for visualization. The bridge requires the typed
route by default so that a service target cannot silently lose its ID.

## Build

This workspace targets PX4 v1.17 (`PX4_Dev/PX4-Autopilot` + `px4_ros2_ws`,
using versioned uXRCE-DDS topics such as `/fmu/out/vehicle_local_position_v1`
and `/fmu/out/vehicle_status_v1`). The PX4 v1.17 message package must be
available in the underlay:

```bash
source /opt/ros/humble/setup.bash
source /home/bb88/research/px4_ros2_ws/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## SITL route check

Start PX4 SITL and the micro XRCE-DDS agent first (MicroXRCEAgent udp4 -p 8888
), then publish a route and
inspect it without arming:

```bash
ros2 launch agri_replant_planner route_planner.launch.py \
  route_file:=/home/bb88/research/agri_replant_ws/experiments/mission_01/baseline/e12/imported_windows/route_waypoints.csv
ros2 topic echo /agri_replant/planned_path --once
```

## Offboard execution

The bridge is deliberately safe by default: it loads and validates the closed
route but does not switch mode or arm. After checking PX4 geofence, local-origin
alignment, altitude, acceptance radius and the emergency-stop path, launch one
sortie as follows:

```bash
source /home/bb88/research/px4_ros2_ws/install/setup.bash
source /home/bb88/research/agri_replant_ws/install/setup.bash
python3 tools/create_experiment.py mission_01 e12_sitl_001
ros2 launch agri_replant_bridge e12_offboard.launch.py \
  run_dir:=/home/bb88/research/agri_replant_ws/experiments/mission_01/runs/e12_sitl_001 \
  sortie_id:=1 flight_altitude_m:=2.0 \
  simulate_drop:=true release_delay_s:=0.0 auto_start:=true
```

The closed-loop C++ mode preserves the planner's service-target order and adds
a 0.1 m lead-in/out to each row pass. The imported E12 baseline launch still
uses its previous nearest-entry row reorder. Each pass starts/ends beyond its
outermost target, so the target is inside a continuous work leg rather than at
a stop point. `planning/route_waypoints.csv` is the C++ planning result;
`execution/execution_route.csv` is the expanded route sent to Offboard. The
legacy E12 reorder must be reviewed if its exact visit order is required.

The bridge publishes a time-parameterized position, velocity and acceleration
reference at 20 Hz. The default work-row speed is 0.3 m/s; transfer and return
legs allow 2.0 m/s. Each straight leg starts and ends with zero velocity and
acceleration, but every service point in the flyby route lies inside a work
leg. Acceleration and jerk limits are configured in
`src/agri_replant_bridge/config/offboard_params.yaml`. Yaw is held at its
initial value. A sustained work tilt over 10 degrees or large tracking error
aborts the mission to RTL; the trajectory limits reduce nominal tilt but do not
constitute a hard PX4 attitude limit. Flight is rejected before arming when the
estimated route motion exceeds 460 s (540 s sortie limit minus 60 s reserve
and 20 s takeoff/landing allowance). Some of the original 16 sorties exceed
this new budget and require re-partitioning; sortie 1 estimates 444 s.

## One-shot drop simulation

For each service target, the bridge predicts the impact position from the
measured aircraft position and velocity:

```text
predicted_release_xy = trigger_xy + velocity_xy * release_delay
impact_xy = predicted_release_xy + velocity_xy * sqrt(2 * release_height / g)
```

It publishes exactly one `/agri_replant/drop_command` when the prediction is
within the configured target tolerance, speed and tilt gates. If the release
window passes without a valid command, the target is logged as `MISSED` rather
than silently counted as treated. `simulate_drop:=true` starts a SITL-only
actuator model that publishes `/agri_replant/drop_feedback`. No physical
actuator is driven. Release delay, outlet height, drift and minimum command
interval must be calibrated to the eventual mechanism; the default model is
idealized and assumes local ground height zero.
The default impact tolerance is 0.04 m, narrower than half the 0.1 m plant
spacing. This is a simulation target, not a claim that the aircraft or payload
can achieve 4 cm field accuracy. `waypoint_tolerance_m=0.35` is used only for
takeoff/depot completion, never for deciding a drop.

Each run writes `execution/offboard_flight.csv` (actual and reference flight
state), `execution/drop_events.csv` (target ID, command time, predicted impact,
misses and feedback) and `execution/execution_route.csv`. After flight, archive
PX4 and QGC logs with:

```bash
python3 tools/collect_flight_logs.py \
  experiments/mission_01/runs/20261013_sitl_001
```

The collector copies rather than removes the original logs. PX4's ULog remains
the source for attitude, control allocation and motor-output analysis.

The bridge waits for Offboard acknowledgement, arms only when `auto_arm` is
enabled, and requests land after the final depot waypoint. If PX4 leaves
Offboard during the mission, it requests RTL.

This is an Offboard position-control integration for SITL/HITL validation. It
does not by itself establish a real-world ENU origin, GPS conversion, a
hardware payload interface, geofence, or aircraft-specific failsafe parameters.
