---
name: agri-replant-figure
description: Plan, create, revise, or audit publication figures for the agri-replant research project, including spatial targets, multi-sortie routes, tracking errors, timing, and targeting outcomes. Use for科研绘图、论文配图、多面板图或图表审查；not for exploratory data analysis alone.
---

# Agri Replant Figure

Make each figure answer one scientific question and expose the evidence needed to challenge the conclusion.

## Required context

Read `../agri-replant-shared/references/metric-dictionary.md` and `../agri-replant-shared/references/evidence-levels.md`. Read [references/figure-architecture.md](references/figure-architecture.md) for the project-specific figure sequence and visual encodings.

## Workflow

1. Write the exact claim, evidence level, comparison, data source, and uncertainty unit before choosing a chart.
2. Map panels to distinct inferential roles: task context, method mechanism, quantitative comparison, robustness, or failure boundary.
3. Preserve spatial geometry and coordinate labels. Mark ENU/NED conversions and depot, work legs, transit legs, targets, and missed targets consistently.
4. Show planned and executed routes as different objects. Show predicted and measured impact as different objects.
5. Use summary statistics with visible distributions or per-replicate points when repetitions exist. Do not create error bars from nested target samples as if they were independent flights.
6. Export editable source plus vector PDF/SVG for line art and an appropriate raster preview. Inspect labels, legends, line weights, panel alignment, and readability at final physical size.
7. Deliver the figure, source/provenance note, caption draft, and a list of evidence limitations visible in the plot.

Visual polish must not hide failures, outliers, interrupted runs, or unmatched experimental budgets.
