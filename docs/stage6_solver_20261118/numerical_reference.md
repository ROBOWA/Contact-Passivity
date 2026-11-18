# Independent numerical reference for Stage 6

Source scope: accepted Stage 5 saved affine problems, not PDF bytes or a new
robot run. The authoritative equation transcription is supplied by the user.
Saved source problems remain untouched:
`results/stage5_boundaries_20261118/late_level2_reconstruction/problem_{00,01,02}`.
New reference artifacts: `results/stage6_solver_20261118/numerical_reference/`.

## Exact projected feasible set

Let `r_i(delta)=(soft_A_i delta-soft_upper_i)/normalizer_i` and let `w_i>0`.
There exists nonnegative normalized slack `s_i>=r_i` with `sum w_i s_i<=Z`
if and only if `sum w_i max(r_i,0)<=Z`. For two rows this is precisely the
three nonempty-subset inequalities

```
w_H r_H <= Z
w_E r_E <= Z
w_H r_H+w_E r_E <= Z.
```

The empty subset is `0<=Z`, already true for the nonnegative LP optimum plus
its existing lexicographic tolerance. All original hard rows, actual torque
boxes and slew boxes remain unchanged. The second objective contains torque
only, so this elimination leaves its feasible projection and optimum exactly
unchanged; it does not freeze either LP slack or replace the lexicographic
problem by a weighted objective. Recover original slacks as
`normalizer_i*max(r_i,0)` after a torque solution. Physical postchecks and the
original nonlinear/successor gates are still required.

## Diagnosis, not a rank-only claim

At saved problem 02 the original torque Hessian is positive definite with
condition number 6021.6743 and diagonal range `9.787e-6..5.890e-2`. Its
nine-variable torque-plus-two-slack Hessian has rank seven. Objective whitening
makes the torque block identity but leaves two zero-curvature auxiliary
slack directions. The human affine row is inactive (zero torque gradient,
upper `+0.07980592`); the controller row and box faces create a thin
`1e-8` weighted-slack-budget wedge near the level-1 optimum. The normalized
active torque-only matrix has seven independent rows, condition about 425.77.

Removing the slack nullspace alone is insufficient: torque-only OSQP with the
same whitening, certified LP warm start, 30k iterations and rho .1/1/10/100
still fails problem 02 and violates original torque/slack postchecks. Thus this
is not evidence that semidefinite rank alone caused the failure. An active-set
method started from the feasible LP vertex handles the narrow optimum face
well in these saved cases. All runs are offline timings, not deadlines.

## Independent reference and certificates

`reference.py` compares torque-only OSQP with SciPy SLSQP. `certify_reference.py`
computes independently checkable LP dual and strictly convex QP dual bounds.
Both use the original Hessian/objective and unchanged hard and lexicographic
bounds. Neither imports the replacement solver implementation.

Whitening is `delta=B*x`,
`B=sqrt(max(diag(H)))*inv(cholesky(H).T)`; then minimizing `.5*x'x` is identical
to minimizing original `J=.5*delta'H*delta` up to the positive scalar objective
scale. Each halfspace is divided by its row norm (minimum `1e-12`) consistently
on both sides. SLSQP uses the original LP torque witness, analytic gradient
`x`, `ftol=1e-13`, maximum 5000 iterations (actual two); no physical row is
relaxed. The reference is an analytical numerical benchmark, not a controller
cap recommendation.

For a whitened solution `x`, nonnegative dual multipliers are found by NNLS
on rows within `1e-7` of active. With `A*x<=b`, every `lambda>=0` gives valid
lower bound `scale*(-.5*||A.T*lambda||^2-b.T*lambda)`. Original primal residuals,
stationarity, complementarity and the primal-dual objective gap are reported;
SLSQP success alone is not the certificate.

| Problem | Level-1 optimum | Reference original J | Original-unit J dual gap | Iterations |
|---|---:|---:|---:|---:|
| 00 | .1370009479476602 | .000610489194099081 | -2.17e-19 roundoff | 2 |
| 01 | .2043401091437035 | .00004692610927464323 | 2.51e-19 | 2 |
| 02 | .2634094279034453 | .0007061707220328467 | 2.15e-17 | 2 |

Problem 02 LP lower and upper bounds both equal `.2634094279034453`;
level-1 dual stationarity is `1.11e-16`. Its level-2 original hard residual
is strictly inside (`-0.0055` maximum), torque box roundoff `3.55e-13 Nm`,
weighted cost exceeds the existing budget by only `1.20e-14`, and whitened
stationarity is `4.53e-15`. Exact raw data, multipliers and halfspaces are in
`*_certificate.npz` and `certificates.json`.

The separate `multioptimum_split` example has one torque in `[-1,1]`, soft
rows `r_H=1+delta`, `r_E=1-delta`, weights one, and Hessian one. Every torque
has optimal slack cost two. The LP vertex is `delta=-1`, slacks `(0,2)`,
`J=.5`; the true second-stage optimum is `delta=0`, slacks `(1,1)`, `J=0`.
This explicitly demonstrates why freezing the LP slack split would be wrong.
The free-split reference attains zero primal/dual gap.

## Commands

From the declared research worktree:

```sh
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python results/stage6_solver_20261118/numerical_reference/reference.py
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python results/stage6_solver_20261118/numerical_reference/certify_reference.py
```

These commands solve saved numerical matrices only. The implementation and
full replay must separately preserve original solver-success decisions,
nonconvergence/fault semantics, physical floors and independent plant gates.
