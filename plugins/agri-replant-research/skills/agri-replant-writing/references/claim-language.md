# Evidence-calibrated claim language

Use verbs that expose the evidence stage.

| Evidence | Prefer | Avoid |
|---|---|---|
| implementation/test | “implements”, “preserves in tested cases”, “passes” | “proves field feasibility” |
| offline | “computed”, “produced under the stated model”, “was feasible in M08” | “completed the mission” |
| SITL | “completed in SITL under …”, “simulated feedback indicated …” | “the physical system achieved …” |
| HITL/bench | “measured on the flight controller/bench” | “validated in the field” |
| controlled field | “observed across N flights in the tested field and conditions” | “robust in rice fields” without broader sampling |
| multi-condition | “generalised across the sampled …” | “universally applicable” |

## Project-specific distinctions

- Say `selection coverage` for the 95% target policy; do not call it treatment success.
- Say `planner estimated time`, `trajectory estimated time`, or `measured flight duration` exactly.
- Say `predicted impact error` until independent physical impact ground truth exists.
- Say `simulated actuator feedback` for the SITL drop simulator.
- Say `optimizer route` and `execution route` separately when row-pass reorder is enabled.
- State that M08 is one documented scenario when discussing generality.

Numbers should carry scenario/run ID, unit, aggregation, and uncertainty where available. Preserve cautious wording from sources; “may” does not become “demonstrates”.

