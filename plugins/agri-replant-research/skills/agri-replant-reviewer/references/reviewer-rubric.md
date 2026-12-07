# Reviewer rubric

Score each dimension as adequate, incomplete, or invalidating, then explain with evidence.

## Scientific contribution

- Is the research question agricultural/robotic rather than only software integration?
- Is novelty separated across target representation, routing, execution, and action?
- Is the closest literature compared using task-relevant dimensions?

## Method validity

- Are inputs and perception assumptions explicit?
- Are objectives, constraints, heuristics, and complexity reproducible?
- Are coordinate frames, route transformations, and target identity preserved?
- Does the release model include the variables needed for the claimed stage?

## Experimental validity

- Are baselines and ablations fair?
- Are tuning and evaluation scenarios separated?
- Are replicate units and uncertainty appropriate?
- Are interrupted/failed runs retained?
- Does the validation stage match the claim?

## Construct and external validity

- Do planning proxies connect to measured flight and target outcomes?
- Is predicted impact distinguished from observed impact?
- Are field, weather, registration, payload, and agronomic effects addressed?
- Is one M08 scenario being overgeneralised?

## Reproducibility and reporting

- Are input hashes, configs, versions, run IDs, raw logs, and derivations available?
- Are optimizer and execution routes both retained?
- Can every reported number be traced to an artifact and formula?
- Are safety settings reported without being marketed as performance?

## Severity

- `blocker`: central claim unsupported or method/comparison invalid.
- `major`: additional analysis/experiment or substantial claim narrowing required.
- `minor`: clarity or reproducibility issue that does not change the main result.
- `clarification`: answerable from existing evidence without changing the study.

Each finding should include affected claim, exact evidence, why it matters, and the smallest decisive remedy.

