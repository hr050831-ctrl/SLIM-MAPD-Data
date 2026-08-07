# Validation

The package is validated from a clean out-of-tree Release build. Validation
covers compilation, the Service Time unit test, representative executions, CSV
consistency, Python syntax, and anonymity checks.

Representative smoke-test configurations:

| Target | Instance | Agents | Tasks | Result |
|---|---|---:|---:|---|
| SLIM | Random 32x32 | 10 | 30 | 30 completed; metrics validated |
| PIBT-NoDist | Random 32x32 | 10 | 30 | completed |
| PIBT with distances | Random 32x32 | 10 | 30 | completed |
| TP | Random 32x32 | 10 | 30 | completed |
| LNS-wPBS reproduction | Random 32x32 | 5 | 10 | completed; zero wPBS failures |
| RMCA | Converted Random 32x32 | 5 | 10 | completed successfully |

The Service Time test checks a task released at step 10, assigned at step 15,
and completed at step 30. The required value is 20, demonstrating that the
five-step queue wait is included; assignment-based accounting would incorrectly
return 15.

`scripts/validate_metrics.py` additionally verifies finite nonnegative values,
completion bounds, and exact relationships between totals and averages.
