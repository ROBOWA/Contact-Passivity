# Late numerical failure and separately verified physical remainder

The first 200 mm-diameter continuous run remains preserved at
`results/stage8_200mm_20261118/continuous_r100_original_budget`.
At **45.700 s**, its new unissued ten-step prefix is rejected because the future
**45.709 s** level-2 OSQP returns status **4, primal infeasible inaccurate**.
The actual supervisor dispatches its valid stored continuation immediately;
this is **not** E-first Brake from Track, even if an E latch follows during Brake.

## Exact numerical reproduction

`stage8_200mm_late_probe` reconstructs all **90,080** native q/v samples before
45.700 s bit-for-bit from the original initial state, with **zero nominal
requested-torque error**. No future realized plant force is used for prediction.
The force port is definitely inactive. Already-sent reserve message 2252 is
recovered by its matched receipt; its payload was queued at 45.700 s and
available at 45.702 s. The five actual prospective affine problems, at
45.705–45.709 s, are saved with original hard rows, units, activity masks,
tolerances, Hessian and lexicographic settings.

The final 45.709 problem reproduces the exact original soft intercepts and
failure with zero difference. Its hard LP is feasible (Phase I zero), and
level-1 primal/dual optimum is **0.3426388798812798**. The human soft row/slack
are omitted and pinned zero according to Stage 7. The torque Hessian is positive
definite, eigenvalues 9.7779e-6 to 0.0589028 (condition number about 6,024); the
augmented slack coordinate has zero curvature. Status 4 therefore is not proof
of true hard infeasibility. See the independently solved original-coordinate
reference and KKT evidence produced by the audit owner.

The preserved source solver recovers only status 7. The new narrowly scoped
solver remedy admits status 4 to the same bounded retry/exact torque-only
recovery **only after a successful finite level-1 LP and finite slack budget**.
It does not change hard rows, objective, optimal weighted-slack budget, floors
or original-plant verification. The numerical reference finds J =
0.0026752370814060607 and a convex primal/dual gap about 1.95e-17; the repaired
candidate agrees to rounding. Solver timings remain offline measurements.

## Physical validation does not follow from solver success

The repaired source-anchor replay preserves the first **nine** successful
prospective torques bit-for-bit. The formerly failing 45.709 candidate now
solves and passes original-plant native verification. With the immutable known
raw packet stream, the prospective E guard occurs at **45.711 s**:
`b_E=0.1473655737978612 J <= theta_E_raw=0.14754066273426847 J`.
No QP is formed at that guard node.

However, the successor after the ten-step prefix is at **45.710 s**, and its
joint Brake/Yield continuation fails. Joint 7 has velocity +0.222194 rad/s and
actual acceleration **+225.731 rad/s²**, with previous actual torque
+0.299912 Nm. The C2 quintic must start from that acceleration. For 80 ms, native
joint-7 speed first exceeds the unchanged **2 rad/s physical limit** at
45.719500 s (first excess 0.003566508 rad/s). All original longer candidate
choices 120/160/240/320 ms also fail that physical speed bound. Contact remains
present; forces stay in approximately 6.79–9.23 N in these short probes. This is
a different cause from the earlier 25 mm contact-loss counterexample.

The additionally authorized shorter same-family probes retain all other
coefficients and gates:

| Brake duration | First result from the same ten-step successor |
|---:|---|
| 60 ms | Physical joint-7 speed limit fails at 45.720750 s |
| 40 ms | Joint-7 speed stays below 2 rad/s; stopped-entry largest joint speed 0.0493517 > 0.030 rad/s |
| 20 ms | Stopped-entry largest joint speed 0.0663496 > 0.030 rad/s |

Two final explicitly authorized interval probes also reject in the **actual
full cache**: 50 ms crosses the joint-7 physical speed bound at 45.722750 s
(first excess 0.006300698 rad/s); 45 ms keeps the physical speed bound but fails
stopped-entry membership at 45.756 s, 0.045507870 > 0.030 rad/s. The original five
candidate durations remain first in both component configurations. Neither
interval duration is added to production, and this bounded search stops without
relaxing any gate. Evidence is in `late_interval_brake_probe/T050_summary.json`
and `T045_summary.json`.

None is admitted; no unverified command is executed or floor clipped. A shorter
**uncommitted nine-step prefix** has a full reactive-program 80 ms continuation:
minimum b_E 0.028363088 J, B_H 0.0042 J, force peak 10.305087 N, stopped-entry
speed 0.018839287 rad/s, and sampled positive fixed-Yield power zero. That proves
a valid action is retained at the original source; it does not prove the next
QP or natural E-first sequence is admissible. These component tests are not
inserted into any continuous run.

## Measured cost of a different fixed primary policy

A 120 ms **primary** policy, independently justified by the earlier contact-loss
case, is also evaluated at the actual pre-QP states. This changes the selected
physical stopping trajectory, not eta or a fabricated threshold. Full reactive
Brake/Yield paths pass for both durations:

| Actual source | b_E | 80 ms R_E+eta_E | 120 ms R_E+eta_E |
|---|---:|---:|---:|
| 45.690 s | 0.160927504 J | 0.147526826 J | 0.153962449 J |
| 45.700 s | 0.154152327 J | 0.147540663 J | 0.153983652 J |

The 45.690 source is itself reconstructed from **90,040** bitwise native states
with zero request error. Its original message order 2251 arrives at 45.693 s;
the actual balance then is 0.158895124 J. Both policies therefore still pass
the raw guard at receipt. The measured 120 ms trajectory adds about **6.44 mJ**
of required reserve. Its 45.700 margin is only **0.168675 mJ**. This gives a
physics-based reason to investigate earlier guard activation with that chosen
policy; it is **not proof** of a new full run, because its larger shaped
threshold can also cause earlier QP correction and alter later work. Archived
post-45.700 samples belong to the stored Brake trajectory, not a hypothetical
continued nominal or changed-policy trajectory.

## Reproduction and artifact paths

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.stage8_200mm_late_probe --baseline-solver-dir results/stage8_200mm_20261118/late_solver_failure_causal --out results/NEW_frozen_failure
$PY -m kuka_table_sim.stage8_200mm_late_probe --repaired-source results/stage8_200mm_20261118/late_solver_failure_causal --out results/NEW_repaired_source
$PY -m kuka_table_sim.stage8_200mm_late_probe --capture-time 45.690 --out results/NEW_earlier_actual_anchor
```

The frozen baseline source pair is loaded into isolated module namespaces;
production globals are not changed. Frozen failure reproduction takes 10.36 s
wall time. The repaired-source command reports its genuine joint-continuation
failure instead of presenting numerical success as complete admission.

Results under `results/stage8_200mm_20261118/`:

- `late_solver_failure_causal/`: actual source/controller anchor, all five
  saved `HardProblem`/QP problems, baseline solver sources and raw known packets.
- `late_solver_failure_frozen_repro/`: original failure reproducible after fix.
- `late_solver_repaired_anchor/`: repaired candidate rows, accepted commands,
  exact nine-torque parity and the separate continuation rejection.
- `late_solver_repaired_tail_diagnosis/`: raw 80/60/40/20 ms native traces and
  requested/applied commands, preserving every actual rejected prefix.
- `late_short_prefix_search/`: verified shorter-prefix route and unchanged source.
- `late_actual_45690_anchor/`, `late_controller_guard_policy_cost_45690.json`,
  `late_controller_guard_policy_cost_45700.json`: actual-state cost evidence.

Compact committed copies are under the adjacent `evidence/` directory.
All conclusions are finite deterministic native-substep evidence. Failure of
this declared policy family is not a proof of physical impossibility or a
hardware safety claim. Any subsequent selected policy/full-run result must be
reported separately from these preserved attempts.
