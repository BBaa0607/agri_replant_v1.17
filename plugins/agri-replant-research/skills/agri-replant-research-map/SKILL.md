---
name: agri-replant-research-map
description: Build or update the research question tree, hypothesis-to-evidence chain, completion state, and next validation gaps for the rice-field UAV targeted replanting project. Use when梳理课题、更新已完成研究、制定研究框架、检查研究进度或规划下一步；not for drafting a manuscript section.
---

# Agri Replant Research Map

Maintain a claim-centred map of the project rather than a chronological task list.

## Required context

Read these shared references before mapping:

- `../agri-replant-shared/references/project-contract.md`
- `../agri-replant-shared/references/evidence-levels.md`
- `../agri-replant-shared/references/artifact-map.md`

Then read [references/research-framework.md](references/research-framework.md). Read [references/current-state.md](references/current-state.md) only as a dated starting hypothesis and verify it against the current workspace.

## Workflow

1. Resolve the scope: whole thesis, one research question, or one development stage.
2. Inspect the newest relevant source, configuration, run manifests, results, and logs. A README can explain intent but cannot upgrade the evidence level of an incomplete run.
3. For each claim, record: research question, hypothesis, method, artifact, metric, evidence level, status, boundary, and next falsifying test.
4. Mark status as `supported`, `partially supported`, `implemented-not-validated`, `contradicted`, or `not started`. Never collapse implementation and validation into one “completed” label.
5. Identify dependencies between gaps. Prefer the next experiment that removes the largest downstream uncertainty, not the easiest item to finish.
6. Deliver a concise research tree, claim ledger, completed work, unresolved gaps, and an ordered validation roadmap. Include exact workspace paths for local evidence.

When updating an existing research document, preserve verified material, revise only claims affected by newer evidence, and show what changed and why.
