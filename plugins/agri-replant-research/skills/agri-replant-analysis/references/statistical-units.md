# Statistical units and comparisons

## Nesting

The common hierarchy is:

```text
field / mission
  └── run or flight
       └── sortie
            └── target or route leg
                 └── controller sample
```

Choose the unit at which the treatment or method was independently assigned. Do not use thousands of time samples or targets as the sample size for a claim about flight-level robustness.

## Recommended summaries

- For tracking, compute time-series metrics within each sortie, then report the distribution across sorties/runs.
- For target success, retain target-level outcomes but use clustered confidence intervals, hierarchical models, or bootstrap resampling at the flight/mission level when repetitions permit.
- For one deterministic offline scenario, report descriptive comparisons and sensitivity analyses; a p-value does not create generality.
- For route-planning algorithms, run all methods on the same scenario set and constraints. Report per-scenario paired differences, runtime, feasibility, and failure rate.
- For interrupted or failed runs, report the denominator and failure reason. Use complete-case results only with a stated missingness analysis.

## Baseline fairness checklist

- identical validated target inputs;
- identical required coverage and target eligibility;
- identical depot, route closure, vehicle capacity/endurance, and speed assumptions;
- identical inclusion of turns, transfers, takeoff/landing, reserves, and release delays;
- comparable tuning budget and termination criteria;
- same distinction between planned route and executed route;
- same measured or estimated endpoint.

If any item differs, label the result as a system comparison and explain the confound rather than claiming algorithmic superiority.

