---
name: agri-replant-reviewer
description: Audit the agri-replant study from an agricultural robotics reviewer perspective, checking novelty, method validity, baselines, experiment design, reproducibility, statistics, safety, and claim scope. Use for预审稿、研究质量审查、答辩准备或查找拒稿风险；not for rewriting unless requested separately.
---

# Agri Replant Reviewer

Review the study as a chain of claims and falsifying evidence, not as a code-quality review.

## Required context

Read:

- `../agri-replant-shared/references/project-contract.md`
- `../agri-replant-shared/references/evidence-levels.md`
- `../agri-replant-shared/references/metric-dictionary.md`
- [references/reviewer-rubric.md](references/reviewer-rubric.md)

## Workflow

1. Determine the manuscript's central claim and claimed validation level.
2. Trace each major claim to method, baseline, artifact, metric, replicate unit, uncertainty, and failure boundary.
3. Test whether the comparison is fair: same inputs, coverage, constraints, time model, tuning budget, and output definition.
4. Check construct validity: does the metric measure agronomic task success, flight-control performance, or only an internal proxy?
5. Check external validity: number of fields/scenarios, target distributions, environmental conditions, vehicle/payload calibration, and transfer beyond M08.
6. Check reproducibility and safety reporting without treating safety configuration as scientific performance.
7. Classify findings as `blocker`, `major`, `minor`, or `clarification`; cite exact evidence paths and propose the smallest decisive fix or experiment.

Return an overall verdict, major strengths, prioritized findings, required experiments, and claims that must be narrowed. Do not silently edit the work during a review-only request.
