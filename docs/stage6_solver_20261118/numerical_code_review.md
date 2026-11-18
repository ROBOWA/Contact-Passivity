# Independent review of the Stage 6 numerical remedy

Reviewed `lexicographic_recovery.py`, the minimal `dual_candidate_qp.py` and
`demo_qp.py` edits, and the focused `test_stage6_lexicographic.py` cases. This
review did not modify executable code, tests, accepted artifacts or run a
physical simulation. It is an implementation review, not receipt of PDF bytes.

## Main/default path

The original level-1 LP, torque whitening, objective, hard physical/account
rows, amplitude/slew box, slack weights/normalizers and lexicographic budget
are unchanged. The default `solve_candidate` formulation remains augmented
OSQP. The default retry wrapper remains numerical-recovery disabled; the demo
candidate explicitly enables it. For the default demo settings, the original
30k and 300k augmented attempts occur first and every earlier successful result
returns without entering the new formulation. Only continued level-2 status 7
permits exact torque-only recovery. Genuine hard infeasibility, injected faults,
other solver failures and solved-but-nonlinearly-rejected candidates remain
separate outcomes.

The subset coefficients are `weights/normalizers`, with every nonempty subset
included. For two shaping rows, these three halfspaces are exactly the
projection of the original nonnegative-slack weighted-budget feasible set.
The tracking objective contains torque only and its Hessian is positive
definite, so the projection preserves the full cost-optimal slack face and
unique torque optimum. Recovered slacks are their minimal positive-part values,
not the LP vertex's frozen split. The standalone API is scoped to at most two
soft rows; more rows receive an explicit failure rather than silently dropping
subsets.

The new solve uses a certified level-1 torque witness, consistent row/variable
scaling, an analytic strictly convex objective/gradient and a finite SLSQP
iteration cap no larger than the existing cap. No hard row is relaxed inside
the optimization. Afterward, the same original-unit hard, torque, soft and
weighted-budget checks still run in `solve_candidate`. The original truth
replay remains in `demo_qp.candidate`, and joint successor/continuation admission
remains in the unchanged caller; a numerical QP solution is not an applied
command by itself.

## Optimality and numerical tolerances

NNLS supplies nonnegative multipliers on near-active rows. For the normalized
halfspaces `A*x<=b`, every such multiplier vector gives a valid unconstrained
Lagrangian lower bound `-.5*||A.T*lambda||²-b.T*lambda`. The implementation
checks stationarity, complementarity and absolute primal-dual gap, rather than
accepting SLSQP success or mere feasibility alone. The tolerance is explicitly
`10*solver_tolerance*max(1,abs(normalized_primal))`; multiply this by the existing
positive `objective_scale` to express the objective-gap tolerance in units of the original
tracking objective J_k. Near-active selection at `1e-7` is a dual-fit heuristic, not a new
primal feasibility tolerance. Original-unit physical/lex checks are unchanged.
The independent saved references attain much smaller actual gaps (up to
`2.15e-17` original objective units) than the acceptance tolerance.

The reviewed tests cover three saved problems against independent original-unit
primal/dual references; the old two failed attempts before fallback; bit-identical
successful legacy output; the BH0 constant first-debit hard conflict; a free
multi-optimum slack split; nonunit weights/normalizers; and rejection of a
feasible but deliberately nonoptimal result. Existing supervisor fault/gate
regressions remain necessary for the complete semantics.

## Explicit API scope and two minor caveats

* An explicit direct call with `level2_formulation='torque_only'` intentionally
  bypasses legacy OSQP, for numerical benchmarks and focused tests. The
  unchanged-success claim refers to the actual default demo retry path, not
  arbitrary explicit solver overrides.
* If `retry_max_iter=None` and recovery is explicitly enabled, the wrapper can
  recover after the first legacy maximum-iteration failure. Both old attempts
  are guaranteed only under the default demo caps.
* The generic wrapper forwards arbitrary kwargs. Supplying
  `level2_formulation='torque_only'` through those kwargs would currently use
  torque-only in the first call while its attempt metadata says `augmented`.
  The actual demo never passes that kwarg, so this does not affect the reviewed
  full-run gate. It should be treated as unsupported wrapper usage or clarified
  in future API validation before claiming the attempt label is universal.

No executable change was requested by this review while the full run is frozen.
These caveats do not identify a violation in the actual default demo path.

## Remaining formulation scope

The numerical remedy does not fix the already disclosed Eq. 18 entry-threshold
initialization discrepancy, or the exact-zero inactive-slack wording gap in
successful legacy augmented solves (small accepted auxiliary roundoff can
remain). The new minimal positive-part reconstruction does give zero slack
for an inactive nonviolated row when this fallback is used. Neither fact
justifies describing the whole implementation as equation-exact.

The user's permanent TerminalYield override, identical fixed piY, both zero
floors, known-input finite continuation coverage, zero dissipation credits and
original-plant verification are outside this solver change. Uniform contact,
uncertainty, intersample, asynchronous and realtime guarantees remain deferred.
