# Project figure architecture

Use only the figures needed for the manuscript's claim chain.

## Recommended sequence

1. **System and evidence boundary** — target input through selection, routing, executable trajectory, PX4, release, and observation. Mark what is simulated versus physical.
2. **Spatial task representation** — raw/validated/selected targets, excluded points, rows/segments, clusters/tasks, depot and field boundary.
3. **Planning comparison** — route topology and matched quantitative results: coverage, distance, sorties, time model, computation, and feasibility.
4. **Executable trajectory** — planned route versus execution route, work/transit legs, reference versus measured trajectory, tracking-error distribution and time budget.
5. **Targeted action** — trigger window, speed/tilt gates, command/feedback/miss counts, predicted versus measured impact where physical ground truth exists.
6. **Robustness and failures** — paired scenario results, sensitivity/ablation, run outcomes, and explicit failure modes.

## Encoding contract

- Keep East on the horizontal axis and North on the vertical axis for ENU maps unless a different convention is explicitly justified.
- Use a stable palette: target, serviced, excluded, work, transit, missed, and depot retain meanings across figures.
- Use line style as well as colour to distinguish planned, executed, reference, and measured paths.
- Preserve equal spatial aspect ratio for field maps.
- Show run/scenario IDs in captions or source notes.
- Put model estimates and measured observations in separate panels or clearly separated encodings.
- Use failure cases as evidence; do not crop them away.

## Caption evidence block

Every caption should state dataset/run, comparison, metric definition, `n` at each relevant level, summary/uncertainty method, evidence stage, and the exact conclusion supported by the figure.

