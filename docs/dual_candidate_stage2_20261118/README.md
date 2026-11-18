# Stage 2: circular task and torque-level candidates, 18 November 2026

Both deliverables are runnable and locally tested. The circle/reference and its
reproduction were completed first and committed separately (`d2c2785`), before
QP/verifier implementation began. The parent increment is accepted Stage 1,
`a195c9b41690ff9cb137d1a02356fd97de426454`, on the continuing branch
`research/kuka-dual-ledger-stage1-20261118`. The user's reproduced equations are
normative; the dissertation PDF is not on this Mac. No PDF wording is fabricated.

The candidate fixture is explicitly **candidate-only**, not an integrating
passivity supervisor or a filtered human-interaction mission. Independent
one-fast-step counterparts share a recorded circle sample; none of the benchmark
candidates is applied to the parent plant. Separate tests do explicitly commit
accepted candidates and compare them bitwise to the verifier. Rejected or
infeasible candidates are never applied and never silently replaced by nominal.

## Circular deliverable

See `../stage2_circle_20261118/README.md`, evidence, and two plots. The existing
normal-force, FT, actuator, posture and recorder paths are reused. Two small
tangential-reference/feedforward extraction hooks preserve the frozen 36 s
legacy reciprocating trajectory bitwise. Circle configuration is radius 20 mm,
period 6 s, orientation 0 rad, and a 1 s quintic angular-speed entry. The circle
starts at the approach-compatible point, then runs at nominal angular speed.
Normal force is `10+0.3 sin(phase)` N after entry.

The 30 s matched/mild-mismatch reproductions each complete 3 turns (3.46567
total), with force RMS error 0.006063 N and tangential path RMS error 1.550 mm.
Approximate native contact solref is 0.021 s versus the unchanged 0.020 s plant;
force-vector RMS prediction error is 0.216893 N. Both executions have the same
physical trajectory SHA256. Ec starts at 20 J, ends/minimizes at 17.908101 J;
BH is exactly 0.05 J. Post-entry-turn Ec slope is -0.03949094 J/s.

Ec has an explicitly authorized 20 J upper cap: 11.423726 J of incoming startup
work is spilled, not hidden or reset. This retains the distinction between real
startup gravitational-energy release and steady cycle decline. Credits remain
zero because native contact storage/dissipation is not certified.

The nominal circle has no newly imposed slew limiter. Its startup maximum is
1102.95 Nm/s by control interval (4411.81 by physics substep). These are measured
baseline values, not a claim that the later candidate slew envelope was enforced
during approach. Contact loss after circular entry raises explicitly; energy
supervisor phase/recovery behavior is deferred.

## Smooth known hand and local sensitivities

`spring_hand.py` supplies deterministic anchor position/velocity/acceleration,
body-local material-point mapping, and the active branch

```
f_H = K_H (x_h-x_c) + D_H (v_h-v_c)
p_H = -f_H^T v_c
a_c = a_c0 + J_H M^-1 tau_a
dp_H/dt = -[K_H(v_h-v_c)+D_H a_h]^T v_c
           +(D_H^T v_c-f_H)^T a_c
```

Contact is exactly inactive outside its scripted cosine-ramp/hold/release
window. Entry/release multiply K,D by the smooth activity window and include
the necessary Kdot/Ddot terms in the power derivative. No force exists when
inactive. Analytic derivatives and Jdot kinematics are checked independently by
deterministic perturbations away from switches.

**First blocker to a stronger exact-native HOCBF claim:** native constraint force
depends on candidate torque. Freezing the current contact gives the required
local affine `J_H M^-1` expression but not the exact native active-contact
acceleration sensitivity. A separate 12 s baseline unit fixture measures a gap
of **0.897433594 (m/s^2)/(Nm)**. The supplied local model reconstructs reference
acceleration, and its own analytic derivative matches frozen-force perturbations,
but it is explicitly approximate for native active contact. Do not promote the
soft HOCBF to an exact native-contact certificate. Complete future native
second-order modeling/admission guarantees remain unresolved.

## QP equations and numerical semantics

`dual_candidate_qp.py` proposes actual torque `tau_nominal+delta_tau`.
`dual_fast_step.py` constructs the rows from an isolated predictor clone with
solref 0.021 s, sampled integration state, and candidate input. Scripted anchor
forces are recomputed at each predicted moving point; no future realized plant
forces are used. Central torque differences use 0.005 Nm. The finite-difference
hard prefix debits are in joules:

```
d_E = integral(P_a-c_T-c_R) + upper_spill_E
d_H = integral(p_H)         + upper_spill_H
d_i_nom(s_j) + gradient_i(s_j) delta_tau <= current actual balance_i
```

Actual balances are `(Ec-Emin,BH)`; physical floors are zero. Native credits are
state-fixed zero. Upper spill is replayed explicitly; no bottom clipping occurs.
Hard rows also cover every joint position/speed, tool workspace/speed, and
contact-force prefix, including independently evaluated final endpoint force.
The declared candidate envelope is joint margins 0.01 rad, speed 2 rad/s,
tool box `(0.35,-0.35,0.145)` to `(0.95,0.35,0.35)` m, tool speed 0.2 m/s,
and force 5–15 N. It is a tested finite-substep envelope, not continuous safety.

Actual actuator magnitude limits remain the original seven motors. Candidate
slew limits are `[300,300,250,250,200,150,150]` Nm/s over the 1 ms fast step.
Neither those limits nor the physical rows have slack. Named postcheck tolerances
are 1e-10 J for energy, 1e-7 in the declared geometry units, and 1e-7 Nm for torque.

Soft rows implement the supplied human HOCBF and controller rate condition:

```
dp_H/dt + (lambda1+lambda2) p_H
  <= lambda1 lambda2 (BH-theta_H_QP) + sigma_H
r_E(tau) <= lambda_E (b_E-theta_E_QP) + sigma_E
```

`lambda1=lambda2=10/s`, `lambda_E=5/s`. The current controller power row uses
actual torque power at the sampled velocity, zero fixed credits, and the active
upper-cap spill branch when applicable. Full cap switching remains in replay.

Level 1 is a HiGHS LP minimizing weighted normalized nonnegative slack,
`sum w_i sigma_i/normalizer_i`. Both weights are 1, with normalizers 1 W/s and
1 W for H and E respectively. Level 2 uses OSQP for the specified tracking cost
at level-1 slack cost plus a named 1e-8 normalized lex tolerance:

```
H = Wtau + L' Jlin' Wv Jlin L + w_omega L' Jang' Jang L
J_k = 0.5 delta_tau' H delta_tau
```

`L` is end-of-fast-step joint-velocity sensitivity from the independent predictor.
The fixture uses `Wtau=diag(1/torque_limit^2)`, `Wv=10 I`, `w_omega=0.1`.
Whitening and a positive scalar objective normalization improve conditioning
without changing the second-level minimizer. Solver tolerance is 1e-9; soft-row
postcheck tolerances are 1e-8 in their respective units. Every solved candidate
is postchecked in original physical units. A nominal zero-correction/zero-slack
case has an analytic global-optimum fast path. Positive slack is **solved soft
relaxation**, never relabeled as hard infeasibility.

Shaping is exogenous: `theta_QP <- clip(theta_raw,old-gamma*Tf,old+gamma*Tf)`.
The jump test uses old `[0.1,0.00015]` J, raw `[0.1,0.02]` J, rate
`[0.5,0.1]` J/s and Tf=0.001 s, producing `[0.1,0.00025]` J. Raw coefficients
and actual balances remain separate, unchanged inputs. Raw Brake guards and
termination reserves are not implemented or substituted for the hard floors.

## Nonlinear verifier and low-force evidence

`FastReplay(sim_truth=True)` uses an isolated copy of the original realized
0.020 s contact model and the same actuator/integrator/hand law as committed
physics. It checks all four 0.25 ms debit prefixes, caps/spill, actual torque,
hard geometry and terminal force. This is an explicitly named simulation-truth
verifier, separate from the intentionally mismatched predictor. Accepted results
are bound to the complete sampled state, balances/caps/previous torque, model
fingerprint and hand identity. Stale state/accounts, changed hand/model, and
unmetered external wrench are rejected. Tests cover active-to-inactive force
clearing and bitwise verified replay versus explicit accepted actual execution.
No jointly valid backup admission is wired; that is Stage 3.

The candidate fixture warms the circle for 12 s without human input, with Ec0=20 J,
cap20, Emin1, BH0=0.0002 J. It then evaluates independent inactive/ramp/active and
threshold-jump counterparts from that sample. Hand: `link5`, local `(0,.04,.12)` m,
K=40 N/m, D=5 Ns/m, fixed anchor 5 mm against the initial point velocity. Peak
known force is about 0.2875 N. These are not successive ticks of a filtered mission.

| Candidate counterpart | QP status | max correction, Nm | truth verdict |
|---|---|---:|---|
| Inactive | solved_nominal | 0 | accepted |
| Smooth ramp | solved | 0.299992 | accepted |
| Active plateau | solved | 0.142197 | accepted |
| Shaping jump | solved | 0.157810 | accepted |

With epsilon=1e-4 Nm, **3/4 independent candidate cases intervene**. Maximum
candidate slew is 300 Nm/s within numerical tolerance. Positive H slack is at
the 1e-8 lex budget in these cases, not evidence of infeasibility. Detailed
normal-force, phase, path indicator, minimum balances, slacks and timings are in
`evidence.json`; original traces/affine rows are in the local output folders.

Maximum mild-model versus original-verifier prefix-debit error is about
9.06e-7 J; maximum affine versus nonlinear-predictor error is about 7.85e-7 J
at the larger tested correction. These are observed errors, not uniform bounds.
Independent small mixed-direction tests also check prefix debits and end velocity
sensitivities without reusing the axis differencing stencil.

**Genuine hard-floor boundary:** a separate counterpart initializes BH0=0 at
run start and keeps it inactive during warmup; there is no mid-run reset.
Activation gives first human debit 1.257265e-6 J, whose gradient with respect to
this held torque is zero because initial point velocity is already fixed. The
QP returns `hard_affine_infeasible`; no candidate is applied. A separate impossible
zero-row test is explicitly an algebraic injection.

**Solved-but-rejected boundary:** a clearly identified verifier-only force band
5–9 N rejects the solved candidates that were proposed under 5–15 N. This is a
test injection, not a claim that the main mild-model cases produced a genuine
nonlinear rejection. Main candidates are all accepted by the unchanged original
verifier; the tests independently demonstrate that a solved QP is rejectable.

All reported timings are measured **offline** wall times. The 1 ms fast step is
a simulation integration/control parameter, not an assumed external deadline.
First active solver startup can cost tens of milliseconds; no realtime claim or
wall-time-based acceptance/rejection is made.

## Reproduction, tests and stopping point

Run from the worktree using the existing project environment. Use NEW output
folders; existing data are preserved.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.circular_study --out results/circle-NEW
$PY -m kuka_table_sim.dual_candidate_study --out results/candidate-NEW
$PY -m pytest -q -s tests/test_circular_reference_stage2.py tests/test_spring_hand.py tests/test_dual_candidate_qp.py tests/test_dual_fast_step.py
$PY -m pytest -q
```

Final focused result: **49 passed**. Full legacy, Stage 1 and Stage 2 suite:
**162 passed**. Both reproduction commands passed their declared checks. Exact
logs, configuration/version information, compact evidence and artifact hashes
accompany this document. Executed outputs are
`results/stage2-circle-20261118/` and
`results/stage2-candidate-final-complete-20261118/`.

This increment stops here. No integrating Brake/Yield/Recover supervisor,
paid-refill policy, terminal latch, third-push mission, backup admission,
continuous invariance, recursive feasibility or physical hardware claim is made.
The previously agreed ordinary-versus-terminal fixed Yield contract remains for
the next supervisor-authorized stage.
