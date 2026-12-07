---
name: agri-replant-experiment
description: Design, prepare, and audit reproducible offline, SITL, HITL, and field experiments for the agri-replant pipeline. Use for实验方案、消融实验、参数试验、SITL/HITL/实飞计划、实验日志或运行完整性检查；not for arming or flying unless the user explicitly requests execution.
---

# Agri Replant Experiment

Design experiments as tests of claims, not demonstrations that the software runs.

## Required context

Read:

- `../agri-replant-shared/references/project-contract.md`
- `../agri-replant-shared/references/evidence-levels.md`
- `../agri-replant-shared/references/metric-dictionary.md`
- [references/stage-gates.md](references/stage-gates.md)

Read [references/run-contract.md](references/run-contract.md) when creating or auditing a run directory.

## Workflow

1. Identify the research claim, falsifiable hypothesis, current evidence level, and target evidence level.
2. Select the stage: offline replay, SITL, HITL, controlled field, or multi-scenario field validation. Do not skip a gate whose unresolved failure could invalidate later evidence.
3. Specify independent variables, controlled variables, nuisance variables, baselines, ablations, replicate unit, repetitions, metrics, and acceptance criteria before execution.
4. Freeze input and configuration snapshots. Use a new immutable `experiments/<mission>/runs/<run_id>` and the project tooling; never overwrite an earlier run.
5. Separate planning route, executed route, vehicle state, release command, actuator feedback, and measured impact evidence.
6. After the run, classify completeness and deviations. Interrupted or missing-artifact runs remain useful diagnostic evidence but are not silently promoted to successful trials.
7. Return an experiment card, execution checklist, expected artifacts, analysis plan, and stop conditions.

Planning an experiment does not authorize switching PX4 modes, arming, actuating hardware, or changing safety parameters. Require explicit user direction immediately before those actions.
