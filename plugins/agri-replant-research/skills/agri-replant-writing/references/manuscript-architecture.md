# Manuscript and thesis architecture

## Contribution chain

Avoid presenting the project as one undifferentiated “complete system”. Separate contributions that can be independently evaluated:

1. coverage-constrained, row-aware target-to-task representation;
2. closed multi-sortie route planning under operational constraints;
3. typed ROS 2/PX4 Offboard execution with plan/execution provenance;
4. release-window modelling and target-event traceability;
5. staged validation from offline to field evidence.

## Section logic

- **Introduction:** agronomic/operational problem → limitations of existing task/routing/execution evidence → precise gap → research questions and bounded contributions.
- **Related work:** organise by the literature taxonomy and comparison dimensions, not by author chronology.
- **Methods:** input assumptions → target processing → planning objective/constraints → executable trajectory → PX4 interface/safety → release model → experiment/metrics.
- **Results:** follow the research questions. Each subsection opens with the tested question, reports decisive evidence, then bounds the claim.
- **Discussion:** mechanism, comparison with prior work, failure modes, simulation-to-field gap, agronomic meaning, limitations, and next tests.
- **Conclusion:** only claims already supported in Results; separate demonstrated capability from planned field validation.

## Traceability table

Before final drafting maintain:

```text
claim | section | local artifact/citation | metric | evidence level |
figure/table | boundary | unresolved input
```

If the table lacks an artifact or verified citation, revise the claim or mark a placeholder.

