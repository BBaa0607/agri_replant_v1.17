# Validation stage gates

## Gate A — Offline integrity

Required before closed-loop execution:

- frozen input and configuration;
- deterministic rerun or explained nondeterminism;
- valid typed, closed depot-to-depot route;
- target IDs preserved;
- coordinate frame and units declared;
- budget feasibility recalculated using the intended execution model;
- baseline/ablation plan fixed.

## Gate B — SITL readiness

Required before an autonomous SITL run:

- build/tests pass in the recorded environment;
- PX4, ROS 2 and simulator versions recorded;
- local origin and ENU/NED transformation checked with a non-arming route inspection;
- `auto_start=false` review completed;
- abort, RTL, geofence, time, tracking, and tilt conditions declared;
- output directories and log collection verified.

SITL promotion criterion should cover route completion, Offboard continuity, tracking metrics, target-event completeness, and absence of unexplained safety transitions—not merely arming or takeoff.

## Gate C — HITL/bench readiness

- flight controller and firmware identity recorded;
- time synchronisation and communication loss tested;
- real actuator disabled for flight-controller tests unless explicitly needed;
- payload bench test has containment and emergency stop;
- command-to-feedback latency and duplicate-command behaviour measured.

## Gate D — Controlled field readiness

- regulatory, site, weather, personnel, geofence, failsafe, and recovery plans completed;
- vehicle and payload calibration current;
- ground-truth target and impact measurement method predeclared;
- test begins with conservative speed/altitude and non-actuating passes;
- stop thresholds cover tracking, attitude, link quality, wind, localisation, payload, and bystander risk.

## Gate E — Generalisation

- repeat across independently chosen target patterns, flights, dates/conditions, and preferably fields;
- analyse nested data at the correct unit;
- report failed and interrupted attempts;
- separate tuning scenarios from held-out evaluation scenarios.

