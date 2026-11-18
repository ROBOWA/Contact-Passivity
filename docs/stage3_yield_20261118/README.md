# Fixed compliant Yield: isolated finite-envelope evidence

This independent Stage 3 component implements one fixed functional policy for
both ordinary and terminal Yield:

`pi_Y(q,v) = qfrc_bias(q,v) - 20/s * M(q) v`.

There is no posture spring, QP, destination/latch argument or tank edit in this
law. Requested torque goes through the shared amplitude/slew intersection,
then actual MuJoCo actuator output and same-time physical velocity settle Ec.
The identical policy is tested for identical normal/terminal entry inputs.
This is a tested finite policy/envelope, **not** a general p_H proof.

## Physical entry, human and tested scope

The entry is the actual 12 s state of the Stage 2 circle, including its nonzero
velocity and previous actual torque. Both paired branches use exactly that
state and the actual settled entry budgets: Ec=18.621133646 J and BH=0.05 J.
No velocity, pose, tank or time is reset during the replay. First pi_Y command
is at absolute time 12 s (up to integration roundoff); all subsequent human
power is included, regardless of any possible supervisor mode label.

The valid envelope uses the known material point `link5`, local
`(0,0.04,0.12)` m, K=40 N/m and D=5 Ns/m. The smooth hand window starts 0.3 s
after first pi_Y, ramps over 0.2 s, holds 1.2 s and releases over 0.2 s. Its
anchor starts 5 mm in world +z from the entry point, then executes a smooth
additional +5 mm motion over relative time 0.9–1.3 s. This is a small upward
push into the permitted workspace, not an arbitrary direction/force envelope.
Force is exactly zero after relative time 1.9 s; quiet settling is checked
through 2.5 s. Human peak force is 0.390900269 N. Fixed Yield does not track the
periodic task or maintain the Track normal-force lower bound: contact may unload.
The verified task-force envelope here is 0–15 N, not Track's 5–15 N band.

All 0.25 ms power evaluations from the FIRST pi_Y command are retained.
Named outgoing-power tolerance: **1e-7 W**. Measured valid-hand maximum
positive p_H and integrated positive human work are both exactly zero in the
sampled data. No positive work was hidden or relabeled as Brake.

## Same-entry coasting comparison and budgets

| Case, 2.5 s | max material-point deflection | Ec final/min | BH final/min | max positive p_H | positive human work |
|---|---:|---:|---:|---:|---:|
| No hand | 0.978482 mm | 18.594638489 J | 0.05 J | 0 W | 0 J |
| Delayed/extra upward hand | 2.667691 mm | 18.425581007 J | 0.050594624 / 0.05 J | 0 W | 0 J |

The maximum **hand-minus-no-hand same-time displacement is 2.404837 mm**,
above the declared **1 mm** movable threshold. This isolates compliant motion
from initial coasting. Extra input during Yield and subsequent quiet settling
are included. Final joint speed in the hand branch is 1.43e-8 rad/s. Motor
magnitude/slew, joint/workspace/force and floor checks all pass; maximum actual
slew is 300 Nm/s within 1e-7 Nm numerical tolerance. Ledger error is below
2.4e-13 J and robot mechanical-energy residual is 4.66e-5 J.

The valid hand branch spends 0.195553 J of controller energy, versus 0.026495 J
without the hand. Compensation and further human-induced motion still consume
Ec and must be included in a terminal reserve horizon. Neither human input nor
unknown task contact dissipation is used as an Ec refund.

## Important counterexample: active opposing hand at natural entry

A separate known hand is already active at the same moving entry, with a fixed
anchor 5 mm against the point's original velocity. It fails the Yield power
criterion even though motor/domain/budget checks pass:

- max positive p_H = **0.005152098 W**;
- integral max(p_H,0) dt = **0.000191706 J**;
- final BH = 0.050243097 J, higher than initial 0.05 J.

The final net balance therefore does **not** reveal its earlier positive work.
This is not accepted as a valid handoff, and the code/tests explicitly preserve
it as a counterexample. Common braking must physically establish a valid
pi_Y entry or report failure; a positive-power pi_Y interval cannot be hidden
by calling it Brake or looking only at terminal net work. No claim is made for
uncontrolled arbitrary users or indefinite yielding.

## Reproduction

From the continuing KUKA worktree:

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m pytest -q tests/test_compliant_yield.py
# 4 passed in 6.81s
$PY -m kuka_table_sim.compliant_yield --out results/yield-NEW
```

The executed result is `results/stage3-yield-final-20261118/`. It contains the
exact physical entry snapshot, three raw float64 physical/ledger traces, per-case
JSON and a summary. `evidence.json`, `validation.txt`, and `artifacts.json` retain
compact evidence and exact local raw-file hashes. No commit/push or hardware
operation was performed by this component task. Integration, guard priorities,
pending-command delay, common paired reserves, and destination latch behavior
are owned by the parent Stage 3 supervisor work and are not claimed here.
