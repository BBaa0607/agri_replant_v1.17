# Evidence levels and claim boundaries

Assign the highest level actually supported by artifacts. A later stage does not erase limitations in earlier layers.

| Level | Evidence | Typical artifacts | Claims allowed | Claims not allowed |
|---|---|---|---|---|
| E0 | Design or requirement | proposal, architecture, parameter choice | “designed”, “intended”, “configured” | performance or feasibility |
| E1 | Implementation verification | source, unit/integration tests, schema checks | logic implemented; specified invariant passes tested cases | mission performance or realism |
| E2 | Offline replay/calculation | frozen inputs, deterministic outputs, baseline comparison | computed coverage, distance, task count, estimated time under stated model | closed-loop flight, physical accuracy |
| E3 | SITL closed loop | complete run manifest, simulator logs, ROS/PX4 state, simulated feedback | closed-loop behaviour in named simulator/configuration | hardware reliability or field robustness |
| E4 | HITL/bench | real flight controller or payload bench data | hardware-interface timing and behaviour under bench conditions | outdoor operation or agronomic outcome |
| E5 | Controlled field trial | calibrated system, environmental record, independent impact measurement, repeated flights | observed performance in the tested field/conditions | broad generalisation beyond tested conditions |
| E6 | Multi-condition validation | multiple fields, target patterns, dates/conditions, vehicles or payload lots | bounded generalisation across sampled conditions | universal performance |

## Promotion rules

- “Implemented” becomes “validated” only when a predeclared metric and acceptance criterion are evaluated.
- A run marked `interrupted`, missing execution artifacts, or lacking configuration snapshots cannot support a successful end-to-end claim.
- Repeating many targets within one flight increases within-flight resolution but does not create independent flight replicates.
- Simulated actuator acknowledgements support message-flow verification, not physical delivery reliability.
- Offline time estimates support capacity planning under their formula, not measured endurance.
- A threshold or safety limit is a configuration fact, not an achieved accuracy statistic.

## Claim ledger fields

For each major claim record:

```text
claim_id
research_question
claim_text
method_or_comparator
artifact_paths
metric_and_unit
experimental_unit
evidence_level
status
boundary_or_counterevidence
next_falsifying_test
```

If a field is unknown, write `unknown` or a concrete missing input. Do not fill it with a plausible value.

