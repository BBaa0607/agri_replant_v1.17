---
name: agri-replant-writing
description: Draft or restructure evidence-bound thesis, manuscript, proposal, and research-report sections for the rice-field UAV targeted replanting project. Use for论文写作、学位论文章节、开题报告、摘要、方法、结果、讨论或结论；use literature skill for new citations and analysis skill for new computations.
---

# Agri Replant Writing

Write from a verified claim ledger, not from a feature list.

## Routing

Read:

- `../agri-replant-shared/references/evidence-levels.md`
- `../agri-replant-shared/references/project-contract.md`
- [references/manuscript-architecture.md](references/manuscript-architecture.md)

Read [references/claim-language.md](references/claim-language.md) whenever wording depends on offline, SITL, HITL, or field evidence.

## Workflow

1. Identify deliverable, section, audience, target venue if known, and source artifacts.
2. Build the paragraph-level argument: question → method choice → evidence → bounded claim → implication.
3. Keep algorithmic planning, ROS/PX4 integration, idealised payload simulation, and physical field validation as distinct contribution layers.
4. Anchor numerical claims to local artifacts or verified citations. Preserve units, scenario identifiers, run IDs, and evidence level.
5. Use placeholders such as `[需要实飞重复数据]` when required evidence is absent. Never invent citations, measurements, statistical significance, or hardware performance.
6. Check terminology and numbers across abstract, methods, results, figures, and conclusion.
7. Deliver the draft plus a short evidence ledger listing supported claims, assumptions, and missing inputs.

Do not label the 0.04 m simulated impact gate as achieved centimetre-level field accuracy. Do not present a single M08 scenario or interrupted SITL run as general field robustness.
