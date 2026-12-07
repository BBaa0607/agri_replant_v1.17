# Topic taxonomy

Route each search to one or more branches. Use the branch fields to decide comparability.

| Branch | Core question | Important comparison fields |
|---|---|---|
| A. Agronomic task | What is a missing hill/plant and what outcome matters? | crop stage, spacing, acceptable delay, treatment success |
| B. Target acquisition | How are missing targets detected and registered? | sensor, precision/recall, localisation error, frame registration |
| C. Target selection | Which targets should be serviced? | coverage objective, exclusion cost, uncertainty, false action risk |
| D. Spatial abstraction | How are rows, segments, clusters, and tasks represented? | topology, spacing assumptions, noise handling, computational cost |
| E. Routing | How are closed multi-sortie missions ordered and partitioned? | depot, endurance, capacity, turns, coverage, baseline and optimality gap |
| F. Executable trajectory | How is a discrete route converted to flyable motion? | dynamics, speed/acceleration/jerk, continuity, tracking controller |
| G. PX4/ROS integration | How is the mission executed safely? | coordinate frames, timing, QoS, failsafes, SITL/HITL/field validation |
| H. Targeted action | How is payload release or actuation timed? | ballistic model, delay, speed, attitude, wind, feedback, ground truth |
| I. System evaluation | How is end-to-end utility established? | replicate unit, task success, failure modes, field diversity, agronomic effect |

Do not treat papers as direct baselines merely because both use UAVs. A comparable baseline must match the task input, required service coverage, route closure, vehicle/payload constraints, and outcome definition closely enough for the proposed comparison.

