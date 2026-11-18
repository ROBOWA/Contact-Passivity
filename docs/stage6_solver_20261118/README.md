# Stage 6 — numerical recovery of the exact lexicographic torque QP

Accepted starting revision: `ff1f28a036c9542bfaf5122e296c17803f3fc43c`, branch
`research/kuka-dual-ledger-stage1-20261118`, continuing worktree
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
Only solver implementation changes are authorized in the full default case.
Historical accepted artifacts and unrelated root edits are preserved.

## Gate A

The authoritative transcription is supplied by the user, attributed to the
nine-page Nov 18 PDF SHA256
`51b86ef9c1f60791f37c16ced8fe6a8581b17c507663c89645e5e624e49473fd`.
That hash is not independently computed here: the PDF bytes are not on this
Mac. `equation_crosswalk.md` maps equations 1–22 to code/tests and labels exact
implementation, permissible instances, finite empirical scope and genuine gaps.

New frozen-original numerical and causal reproduction:
`results/stage6_solver_20261118/gateA_saved/`.
The 63.212 s future problem again fails at both 30,000 and 300,000 iterations;
its hard LP is feasible, Phase-I zero, level-1 optimum
`0.2634094279034453`. The separate BH=0 case remains genuinely hard-infeasible:
first debit `1.2572652916805338e-6 J`, first torque gradient zero. The explicit
9 N nonlinear-verifier injection is a third category, not either of those.
Causal reconstruction matches 204,840 past native q/v states bitwise, requests
within `5.084e-11 Nm`, and all 13 arrays in each preserved reconstructed problem
00/01/02. This does not compare against the never-saved original future matrices.
See `saved_problem_reproduction.md` for exact commands and source provenance.

## Numerical diagnosis and remedy

The original nine-variable Hessian has rank seven: both auxiliary slack
variables have zero curvature. The torque Hessian is positive definite with
condition number about 6021.7. The optimal slack budget leaves a thin `1e-8`
face adjoining actuator/slew boundaries. Removing null directions alone does
not fix OSQP: the torque-only version still fails at 30k over four tested rho
values. These observations motivate, but are not a sole-cause proof for,
the certified active-set numerical recovery described below.

Original successful augmented OSQP decisions are preserved. The demo still
tries the existing 30k solve and existing 300k retry, with unchanged rows,
objective, scaling and tolerances. **Only continued numerical nonconvergence**
enables the new exact torque-only formulation. No force timing, budgets,
margins, shaping rates, delays, physical limits or terminal policy changes.

For `r_i=(A_i delta-b_i)/normalizer_i`, nonnegative minimal slack is
`max(r_i,0)`. At the unchanged level-1 budget `z*+lex_tolerance`, all three
nonempty subset inequalities for two rows are exactly equivalent to
`sum weights_i max(r_i,0)<=budget`. They preserve all optimal slack splits;
no LP vertex slack is frozen. The torque objective remains Eq. 13, whitened
by the same invertible B into `0.5*z.T*z`, with no regularizer or surrogate.

SLSQP uses analytic gradients, the certified LP witness and scaled linear
constraints. Its cap is at most 5000, below the existing caps; objective
stopping tolerance is tightened to at most `1e-13`. Original-unit hard,
actuator, soft and lex checks remain unchanged. A nonnegative dual witness,
stationarity, complementarity and primal/dual objective-gap checks additionally
reject a feasible but nonoptimal answer. The named normalized optimality
threshold is `10*solver_tolerance*max(1,normalized_objective)`; this is an
objective/numerical metric, not an increase of a physical floor tolerance.
`J_k` and its dual bounds are tracking-objective values, **not energy joules**.

Independent references and dual certificates:
`results/stage6_solver_20261118/numerical_reference/`.
Problem 02 solves in two iterations at
`J_k=0.0007061707220328467`, with dual lower bound
`0.0007061707220328252`. A synthetic multi-optimum face permits slack
redistribution and achieves J=0 instead of the initial LP vertex's J=.5.
See `numerical_reference.md` and `numerical_code_review.md`.

## Gate B quick window

`results/stage6_solver_20261118/gateB_late_window/` reconstructs the actual
63.210 s state and causal controller memory, then tests three candidates
through 63.213 s with the original plant gate. All three pass. Old 00/01
actual torques are bit-identical; the formerly failing 02 solves in two
iterations. Its repair costs 0.003791 s including LP, 0.002745 s level 2;
including the two retained failed attempts costs 0.55354 s. These are offline
measurements, not realtime performance. The quick window is candidate-only,
not a complete supervisor/continuation certificate and is not inserted into
any full run. See `late_candidate_probe.md`.

## Full default run and validation

Full run command (no configuration overrides, no late-anchor insertion):

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.continuous_demo --out results/stage6_solver_20261118/continuous_default_repaired
$PY -m pytest -q tests/test_stage6_lexicographic.py tests/test_dual_candidate_qp.py tests/test_demo_qp.py
$PY -m pytest -q
```

Full-run source hashes, actual accepted base, and unchanged initialization:
`results/stage6_solver_20261118/full_run_provenance.json`. The runner's legacy
`config.source_base_commit=a36032b...` field denotes its historical origin;
the Stage6 provenance identifies the actual source, avoiding a false claim
that this new run executed at that old commit.

Final measured acceptance is recorded in `progress.json` and
`evidence/continuous_evidence.json`: **31/31 gates pass**.
The existing renderer and diagnostic tools read only actual saved logs:

```sh
$PY -m kuka_table_sim.continuous_demo_diagnostics --results RUN --outdir NEW_DIAGNOSTICS
$PY -m kuka_table_sim.continuous_demo_visuals --results RUN --out NEW_VIDEO.mp4 --fps 20 --backend native
```

Saved-problem fixtures and independently certified bounds are committed under
`tests/fixtures/stage6_lexicographic`. Frozen independent reference sources are
in `reference_sources/`; they are not imported by production code. To rerun
those scripts, copy them into a **new** result folder first (their output is
relative to `__file__`), run from the worktree with `PYTHONPATH=$PWD`, and retain
the preserved Stage5 problem paths. The frozen original reproduction also
requires `git show ff1f28a:kuka_table_sim/dual_candidate_qp.py` and the unchanged
Stage5 causal driver copied beside its new execution copy. Do not run scripts
in a historical result folder or overwrite an accepted artifact.

## Genuine remainders and finite scope

This solver repair does not change previously accepted supervisor behavior:
Eq. 18 initialization to raw threshold on entry from non-QP mode is absent;
shaping also advances during non-QP modes. The inactive human row can require
slack under some stale shaping histories. These are genuine formulation
remainders, not fixed or hidden by numerical recovery. Current switching
reserves include already committed prefix plus Brake/Yield; they are not
separately proved immediate-Brake-only quantities at every node.

Native contact/impact storage and dissipation are not certified; zero credits
remain. No continuous invariance, uniform asynchronous/intersample bound,
robust arbitrary-human recursive feasibility, realtime deadline or hardware
readiness follows. Known finite modeled input, verified physical prefixes and
shared fixed piY envelope continue to delimit the study. TerminalYield keeps
the agreed permanent latch, with no refill/rejoin. No hardware or push occurs.

Final measured result and artifact paths: **[result.md](result.md)**. The default
run passes the stricter E-first gate with no rejected-proposal fallback.
