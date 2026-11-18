# Stage 7 sampled inactive-human contract

Baseline: `55de11b84fa8f727423e2bdb853dfa7142da9aa7`.
This addresses the supplied p3 §4.2 / Eq. (10) active-branch clause and the
inactive slack in p4 Eq. (14); physical human work is not disabled.

## Before and after

The frozen no-dynamics baseline probes are in
`results/stage7_conformance_20261118/baseline_before/summary.json`.
For absent hand, empty CompositeHand and future direct input, qvel=0,
BH=0.01 J and shaped thetaH=0.02 J: the baseline emits A_H=0,
upper_H=-1, and solved sigmaH=1.0000000033264411. These three cases fail the
exact inactive-slack contract despite modeled force/power being zero.

The independent live probes in
`results/stage7_conformance_20261118/port_after_independent/summary.json`
repeat them without advancing dynamics: all three now emit the inactive
placeholder bound 0, omit the human row/variable, and report sigmaH **exactly
0**. Active zero-power and zero-force-onset rows are retained in both versions.

## Activity and branch semantics

`human_activity.human_branch_status(hand,t,sample)` uses a finite CURRENT model
time. Supported structured programs are the exact existing SmoothHandAnchor,
CompositeHand and DirectSmoothWrench types, with their known inclusive
[start,end] contact windows. `hand=None` declares no modeled human port.
Unknown/custom callbacks retain the row conservatively; a custom/stale
`contact_active=False` signal alone is not trusted.

Neither force magnitude, pH, point speed nor window amplitude establishes
inactivity. In particular:

* A known start/end transition remains active even when its smooth-window
  amplitude is zero and `sample.branch` is named `inactive` at an endpoint.
* A plateau with zero point power remains active, as does a declared active
  zero-amplitude direct-force program.
* A clearance gap between disjoint known episodes disables the row; the next
  onset re-enables it using its branch model.
* Just before an onset the sampled soft row may be inactive. The native-step
  replay still evaluates the actual future input, human work and hard floor.
  The dedicated BH=0 candidate-only test demonstrates a positive future debit
  and energy-prefix rejection; it is not an admitted zero-budget supervisor run.

Both FastReplay and DirectFastReplay preserve their public two-row arrays for
index/telemetry compatibility. An inactive row has A_H=0 and upper_H=0, with
`soft_enabled=[False,True]` and a detailed `human_branch` record. Those arrays
are placeholders: the inactive row is OMITTED from the QP, not enforced with
a free slack or inferred from a zero coefficient.

## Solver and caller audit

`solve_candidate` validates explicit Boolean applicability and recursively
solves only enabled soft rows with the same H, hard debit/geometry matrix,
actuator magnitude/slew box, gains, objective tolerances and lexicographic
budget. Reported sigma is expanded back to the original indexing with literal
zeros in omitted positions. Thus weighted normalized slack and J are exactly
the reduced controller-row problem; inactive sigma cannot acquire auxiliary
roundoff. Stage 6's certified torque-only recovery works on that same reduced
problem. A negative constant physical debit row remains hard-infeasible even
when human shaping is disabled.

The actual candidate callers are threaded: `demo_qp.candidate`,
`stage3_supervised_study.candidate`, and `dual_candidate_study.propose` pass the
mask. The first two filter `active_soft_rows`, so an inactive placeholder with
zero residual is not falsely labeled an active human HOCBF. Cheap nominal and
accelerated zero-only checks see the zero inactive placeholder, while still
running the original nonlinear prefix and joint continuation gates.

New saved problems/capturers preserve `soft_enabled` as a matching Boolean
array, including `affine_rows.npz`, Stage5 direct-adapter diagnostics and
reconstruction/late-probe captures. `replay_saved_qp` forwards it to the solver.
Historical problems without this optional field retain their original row
applicability; activity is not guessed from archived zero coefficients, and
accepted old files are not rewritten.

The conditional recovery admission additionally requires a known modeled
inactive branch instead of accepting force/power zero as contact clearance.
It retains the independent raw guard and human physical-account checks.

## Focused verification

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m pytest -q tests/test_stage7_inactive_port.py tests/test_spring_hand.py tests/test_stage5_wrench.py
```

**37 passed in 4.76 s**. Coverage includes no hand, smooth/composite/world/body
prescribed paths, BH below shaped theta with zero motion, active zero power,
zero-force onset, re-entry, unknown stale callback and future native debit
rejection. The separate central soft-mask tests compare both solver numerical
formulations against the reduced problem with nonunit weights/normalizers,
retain active zero-power slack and prove the human hard floor is not masked.

This does not establish arbitrary-force, intersample, contact-storage,
uniform asynchronous or realtime guarantees. Those approved study limits,
input/force semantics and zero physical floors are unchanged.
