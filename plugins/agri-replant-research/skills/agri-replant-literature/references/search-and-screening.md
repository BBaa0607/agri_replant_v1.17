# Search and screening protocol

## Query construction

Combine one term from each relevant block and retain the exact query:

- task: `rice missing hill`, `missing plant`, `targeted replanting`, `precision operation`, `spot treatment`;
- platform: `agricultural UAV`, `multirotor`, `PX4`, `ROS 2`, `offboard control`;
- method: `vehicle routing`, `multi-sortie`, `row-aware path planning`, `trajectory planning`, `payload release`;
- evidence: `field experiment`, `SITL`, `HITL`, `tracking error`, `placement accuracy`.

Search broader synonyms before concluding that the exact phrase “UAV replanting” has little prior work. The closest evidence may come from aerial seeding, targeted spraying, precision dropping, orchard operations, or row-crop routing.

## Source priority

1. peer-reviewed original studies and systematic reviews;
2. standards and official platform documentation for technical behaviour;
3. theses or high-quality preprints when peer-reviewed evidence is absent;
4. vendor material only for product specifications, clearly labelled.

## Screening record

For each candidate record title, DOI/URL, year, venue, branch, inclusion decision, exclusion reason, validation stage, experimental unit, baseline, metrics, and a one-sentence relevance judgment.

Exclude or down-rank work when the full text cannot establish the needed method or evidence, but do not fabricate missing details. Distinguish “not reported” from “not performed”.

## Synthesis matrix

Use columns:

```text
study | task/input | method | constraints | validation stage |
baseline | experimental unit | metrics | key result | limitation |
transferable design | relevance to current claim
```

End with: established knowledge, disagreements, untested assumptions, and the precise gap this project can address.

