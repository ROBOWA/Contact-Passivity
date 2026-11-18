# Read-only Stage 7 evidence reader

`kuka_table_sim/stage7_evidence.py` reads complete saved artifacts; it never
advances a model, changes a controller/account, or invents a continuation.
Its default accepted reference is the preserved Stage 6 repaired run.

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage7_evidence \
  --run results/stage7_conformance_20261118/continuous_default \
  --out results/stage7_conformance_20261118/continuous_default_evidence.json
```

Choose a fresh output; an absent final summary is rejected rather than treating
a running checkpoint as a completed proof. `--skip-kinematics` is for reader
component checks only; full validation retains read-only FK/Jacobian geometry.
No dynamics/integration is performed by that geometry computation.

The reader reuses Stage 6's 31 ledger, limits, work, compliance, E-first,
recovery, unchanged-config and original-model-prefix checks. Stage 6's exact
whole-runner AST equality is replaced by a stricter targeted comparison for
this increment: `shape_schedule` may implement activation/raw forecasting, while
`plan_prefix` and `run` may contain only the **nine exact enumerated guard-stop
transforms** validated by the reader. It removes those precise AST fragments,
not whole functions, then requires all remaining top-level AST to match.
`DemoConfig`, `initialize` and `make_episode` remain exactly identical; normalized
`plan_prefix`/`run` must also be identical. An unrelated in-loop gain change,
helper or import is rejected. `reader_checks/guard_AST/summary.json` records
all nine recognized transforms and an unrelated in-run mutation is rejected.

Eleven additional gates check actual shaping entries vs normal limiter updates,
once-per-tick and componentwise gamma*Ts bounds, no update/activation on guard
or non-QP ticks, no in-active-mode resets, Recover→Track retention, exactly zero
inactive slack/no active HOCBF label, current structured inactivity, and row
retention for active zero-power samples. Pending QP dictionaries on Brake
ticks are explicitly treated as precomputed earlier commands, not new online
QP permission; `qp_allowed` and `qp_activation` govern actual-time activity.
Accelerated solved-nominal recovery rows may not carry a full soft-model
dictionary; that metadata coverage count is explicit and their implementation
is covered by focused/source tests, not inferred from logged zero force.

All 50 native arrays are compared against Stage 6 with numeric-bit equality and
Unicode-value equality. Rendered fast overlay fields (including both raw and
shaped thresholds), modes, reference/force/correction and hybrid event timings
are compared separately. `need_new_visuals=false` only when all relevant
physical arrays, overlays and timings match; new flags alone do not trigger a
claim that physical data differ. First differences do not assume the Stage 6
late solver timestamp. Failure receipts retain the actual runner's first
condition or missing demonstration coverage instead of labeling all failures
solver infeasibility.

Pure reader checks are in
`results/stage7_conformance_20261118/reader_checks/summary.json`:
five cases cover valid activity/guard/limiter/handoff behavior, rejection of
online-QP permission on a guard, even tiny nonzero inactive slack, active
zero-power disabled rows, and an AST change outside the allowed function.
A historical Stage 6 visual self-comparison correctly yields no need to encode
new visuals. These are diagnostic checks, not simulation evidence.

The reader separately recognizes a legal shaping/QP attempt that occurs while
Track is permitted and is followed by a later **same-tick** candidate-failure
Brake dispatch. Final dispatch-row `qp_allowed=false` does not retroactively
make the earlier update illegal. Event chronology must show shaping in a
QP-active mode, then readiness, then the exit; an injected update after Brake
is rejected. `reader_checks/chronology_check.json` tests both directions. This
classification does not erase a real rejected candidate or make the scenario
pass. The first actual-source rejection and its distinct unapplied prospective
failure timestamp are retained separately from an applied runner failure and
from missing demonstration coverage.

The guard-before-QP integration extension was justified by the exact causal
first-failure probe: a raw H guard already known for 25.813 s must preempt the
Track QP that became physically infeasible at 25.814 s. This is part of the
requested offline ordering contract, not permission to alter force/torque
limits or the scenario. See `first_failure_diagnostic.md`.

Coverage is explicit: actual activation, inactive-port samples, active zero-power
samples and Recover→Track handoff must be observed before their corresponding
full-run conformance check is counted true. An unobserved handoff is not a
violation of the limiter formula, but cannot establish that full-run criterion.
The separate focused before/after contracts remain independent evidence.
