# Research framework

Organise the thesis as connected research questions. Adjust wording as evidence evolves.

## Central question

How can a PX4-based UAV convert rice-field missing-plant targets into safe, efficient, and verifiably accurate targeted field operations under vehicle, time, and agronomic constraints?

## Question tree

### RQ1 — Target representation and service selection

- How are validated missing points represented with row and target identity?
- What does the 95% service policy exclude, and what agronomic cost can exclusion or bridging cause?
- How sensitive are task abstractions to spacing, noise, and clustering parameters?

### RQ2 — Constrained multi-sortie route planning

- How should row structure, depot return, service order, endurance, and point limits be combined?
- Which baseline families are fair: Euclidean TSP/VRP, row-aware heuristics, clustering-first routing, or coverage planning?
- Do improvements persist under identical coverage and execution-time accounting?

### RQ3 — Executable trajectory and PX4 integration

- Can the discrete plan be transformed into continuous row passes without losing target identity?
- Does ROS 2/PX4 Offboard tracking remain within predeclared error and safety bounds?
- What changes between optimizer route and executed route, and what does that do to cost?

### RQ4 — Release timing and target outcome

- How do speed, altitude, delay, outlet geometry, attitude, and wind affect the release window?
- Does the prediction model match measured impact after calibration?
- Which failures arise from trigger, actuator, vehicle tracking, or target registration?

### RQ5 — System validity and generalisation

- Does the full chain work in offline, SITL, HITL, and controlled field stages?
- How robust is it across fields, target patterns, conditions, and payload batches?
- Which claims remain simulation-only, and which are agronomically meaningful?

## Output structure

For each RQ provide:

1. hypothesis;
2. current method;
3. decisive artifact and metric;
4. strongest evidence level;
5. status and counterevidence;
6. smallest next falsifying experiment;
7. dependent thesis sections and figures.

