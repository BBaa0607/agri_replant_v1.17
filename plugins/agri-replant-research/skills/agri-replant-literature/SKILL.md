---
name: agri-replant-literature
description: Search, screen, and synthesize literature for rice-field missing-plant detection inputs, agricultural UAV targeted operations, multi-sortie routing, PX4/ROS 2 execution, and payload targeting. Use for文献检索、文献综述、研究现状、理论依据、对比方法或引用证据；not for general paper translation.
---

# Agri Replant Literature

Build a literature evidence map that serves a specific research claim.

## Routing

Read [references/topic-taxonomy.md](references/topic-taxonomy.md) to classify the question. Read [references/search-and-screening.md](references/search-and-screening.md) before a new search or systematic update. Load `../agri-replant-shared/references/project-contract.md` when judging whether a paper is technically comparable to this project.

## Workflow

1. State the claim or gap the search must support, the date range, and the relevant taxonomy branches.
2. Search current primary sources and authoritative documentation. Prefer peer-reviewed papers for scientific claims and official PX4, ROS 2, Gazebo, or hardware documentation for platform facts.
3. Record query, database/source, search date, inclusion reason, exclusion reason, and accessible identifier such as DOI.
4. Extract comparable elements: field/task model, input uncertainty, vehicle and payload, routing constraints, trajectory/control layer, validation stage, baselines, replicate unit, and metrics.
5. Separate what the paper reports from what is inferred. Do not infer field validity from simulation-only work.
6. Deduplicate by DOI and title, then produce an evidence matrix and a synthesis organised by competing approaches and unresolved gaps—not one paragraph per paper.

Do not restrict the search to Nature/CNS. Agricultural engineering, robotics, precision agriculture, control, and operations-research venues are primary for this topic. Never invent a citation or bibliographic field; mark unverified fields explicitly.
