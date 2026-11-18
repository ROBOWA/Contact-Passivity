# Stage 2 deliverable 1: true planar circular reference

This independently runnable task-reference increment precedes the candidate QP
and nonlinear verifier. It preserves the native KUKA scene, existing normal
force feedback, FT measurement, gravity compensation, posture objective,
actuator amplitude clipping and Stage 1 physical-power recorder. It introduces
no energy hybrid supervisor, backup policy, estimator or hardware behavior.

## Reference and entry

`CircularForceController` subclasses `ForceApproachController` through two
small vector-reference/feedforward extraction hooks. The default hook uses the
legacy arithmetic unchanged. The frozen 36 s Stage 1 nominal trajectory hash
is reproduced bitwise in the regression test.

The task is a genuine planar circle, not a closed polyline or a reciprocating
stroke: radius **0.020 m**, period **6 s**, orientation **0 rad** in world x/y.
The reference starts at the compatible approach point
`(0.5486063531982613, 0) m`; its center is
`(0.5286063531982613, 0) m`. The normal direction and tool orientation remain
the existing controller's task. In the executed run the circle starts at
**8.705 s**, after normal-force acquisition/ramp/settling.

Let `u=clip(elapsed/1 s,0,1)` and `omega=2*pi/6`. During the 1 s entry,
angular velocity is `omega*(10u^3-15u^4+6u^5)` and phase is
`omega*1 s*(2.5u^4-3u^5+u^6)`. Thereafter phase is
`omega*(elapsed-0.5 s)` at constant speed. Position is
`x_ref + R*((cos(phi)-1)*e1+sin(phi)*e2)` in the plane. Analytic position,
velocity and acceleration agree with deterministic finite differences.
The entry is C2 and starts without a position/velocity/acceleration jump.

The phase-dependent normal target is **`10+0.3*sin(phi) N`**, after the
original approach/force ramp. Tangential feedforward uses the actual circular
reference velocity direction, retaining the existing coefficients and physical
actuator-power path. The nominal circle branch explicitly raises on contact
loss after entry; integrated phase governance/recovery is a later supervisor
responsibility, not a silently invented behavior here.

## Geometry, budgets and physical channels

The reference x/y bounds are `[0.50860635,0.54860635] x [-0.02,0.02] m`.
The actual recorded x/y bounds are approximately
`[0.50674141,0.55045739] x [-0.02125377,0.02151385] m`, well within the
tabletop footprint `[0.35,0.95] x [-0.4,0.4] m`. There are no unexpected
contacts in the executed no-human envelope.

Use `Ec0=20 J`, `Emin=1 J`, physically authorized upper spill cap **20 J**,
`BH0=0.05 J`, human cap 0.1 J. The initial approach's real recovered
gravitational energy is spilled at the upper cap; no account is reset or
reinitialized during the run. Task/robot dissipation credits remain zero.
Measured Ec upper spill is **11.42372575 J**. This keeps the later circle
budget finite without interpreting startup resource gain as steady recharge.

## Executed 30 s result

| Quantity | Matched predictor | Mild predictor mismatch |
|---|---:|---:|
| Phase turns / completed turns | 3.4656667 / 3 | identical |
| Phase-dependent force RMS tracking error | 0.00606306 N | identical |
| x/y path RMS error | 0.00155004 m | identical |
| Predictor contact-force vector RMS error | 0 N | 0.21689314 N |
| Ec initial / final / minimum | 20 / 17.90810090 / 17.90810090 J | identical |
| BH initial / final / minimum | 0.05 / 0.05 / 0.05 J | identical |
| Mean Ec slope after entry turn | -0.03949094 J/s | identical |
| Peak actual torque/limit | 0.166585 | identical |
| Requested clipping count / actual-vs-ctrl error | 0 / 0 Nm | identical |
| Maximum discrete robot-energy residual | 0.00100429 J | identical |

The independent predictor changes only normal-contact time constant
`pair_solref[tip_tabletop,0]` from **0.020 to 0.021 s**; plant parameters and
nominal control are fixed. Both complete integrated trajectories have SHA256
`fe12fcb60d79eeeda0619a0b6a87576862a38c8340b6e202ba2683f47354176b`.
Since prediction is not used to reimburse energy or select torque in this
deliverable, the paired resource profiles correctly coincide.

The second/third complete turns lose **0.23709000 / 0.23676183 J** in
5.999 / 6.000 s. The first complete turn includes the smooth entry ramp and
is separately reported; it is not used in the quoted steady slope.

### Slew audit: do not claim a new rate limiter

Legacy nominal startup is not slew-limited. Maximum applied control-tick jump
divided by the 1 ms control period is **1102.95185 Nm/s** (joint 2).
The same held-command jump divided by a 0.25 ms physics step is
**4411.80738 Nm/s**. Both definitions are logged explicitly. No new hard rate
limit is claimed for nominal approach. Subsequent candidate-QP fixtures must
enforce their declared actual torque/slew limits at an admitted stable state;
they must not retroactively label this legacy startup as rate-limited.

## Reproduction and tests

From the validated isolated worktree:

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m pytest -q tests/test_circular_reference_stage2.py
$PY -m kuka_table_sim.circular_study --out results/circle-stage2-NEW
```

Focused result: **4 passed in 4.76 s**. The executed study is
`results/stage2-circle-20261118/`, with matched/mismatch summaries,
`physical_ledger.npz` (every 0.25 ms float64 physical row),
`baseline_recorder.npz` (existing recorder at 1 ms export),
`circle_control.npz` (reference/phase/target diagnostics), and
`circle_profiles.png`. `summary.json` reports both cases and equality checks;
all declared checks passed. Some additional descriptive summary bounds/slew
fields were derived from these same saved logs after execution; no plant was
rerun to add them. The runner regenerates these fields directly.

Public interfaces are in `kuka_table_sim.circular_reference`:
`CircleConfig`, `circle_phase`, `circular_offset`, `CircularForceController`,
`make_circular_sim` (alias `make_circle_sim`). No-human evidence is sufficient
for this reference deliverable only. It does not establish QP safety,
closed-loop passivity, continuous invariance, recovery or terminal-Yield claims.
