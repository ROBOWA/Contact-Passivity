# Conservative gravity settlement / 重力势能直接结算

This opt-in study changes the controller permission account, not the plant
torque dynamics, gravity compensation, human-work sign or certified physical
limits. Stage10 and the `actuator_work` default remain separately reproducible.

## Coordinate and storage identity

Let `E_old` denote the uncapped whole-actuator-work account and fix the actual
admission posture `q0`. Define

```text
E_new(t) = E_old(t) + U_g(q(t)) - U_g(q0)
U_g(q)   = -sum_body m_body * (x_COM_body(q) - x_reference) dot gravity
```

All attached bodies, the actual model gravity and one fixed reference are used.
Changing the potential zero adds only a constant; it cannot fund a trajectory.
The exact coordinate identity is

```text
K + U_g + E_old = K + E_new + U_g(q0).
```

If a verified passive task storage `S_T` exists, retain it on both sides. The
current native contact experiment does not certify that decomposition; the
identity is not a new continuous contact-passivity proof. The independent human
bank `B_H` is not silently added to this physical-plus-controller storage.

For a continuous model, the signed new debit rate is
`r_E = P_a - dU_g/dt - c_T - c_R`, with
`P_a = tau_actual dot qdot` and `dU_g/dt = G(q) dot qdot`,
`G(q)=grad U_g(q)`. Positive `G dot qdot` raises gravitational storage. A negative
potential change is a negative exchange, not a one-sided gravity credit.
Nominal gravity/Coriolis torque compensation still occurs once in the actuator
path. This is conservative accounting, not a physical battery-regeneration
measurement or a newly credited dissipation source.

## Native step, caps and payments

On every executed native0.25ms substep, first measure actual actuator work
`W_a=dt*(tau_actual dot qdot)` using the original physical channels. Evaluate
`U_g(q_start)` and `U_g(q_end)` at the actual beginning/end poses on private
kinematic data, without refreshing the plant's force sensor. Then settle once:

```text
B_E_raw^+ = B_E^- - W_a + [U_g(q_end)-U_g(q_start)] + verified_credits
upper_spill = max(0, B_E_raw^+ - available_cap)
B_E^+ = B_E_raw^+ - upper_spill
```

There is no lower clipping/reset. A paid transfer is a separately admitted
atomic bookkeeping jump `(B_E,B_H)^+=(B_E-Delta,B_H+Delta)` before the applicable
next native step. Its no-human dwell, full-payment and joint continuation
checks use the new E bank. Human settlement remains
`B_H^+=B_H^- - dt*p_H - H_upper_spill`, with
`p_H=-f_H dot J_H qdot`; human input can legitimately recharge H. No human or
contact-model residual is used as controller credit. Verified task/robot
dissipation credits remain zero in this native study.

When caps are applied independently, old and new capped banks are not related
by a potential shift alone. On an identical physical trace with identical
initial banks, credits and payments,

```text
B_E_new_capped = b_E_old_capped + (U_g-U_g0)
                 + cumulative_old_spill - cumulative_new_spill.
```

Consequently the new mode is a different admission/guard policy once its caps
and finite reserve constraints operate. An old cap history or accepted route
cannot be reused by changing a display label.

## Prediction, reserves and scope

The same signed residual debit must appear in actual settlement, each predictor
prefix, original-model independent verification, queued/held commands, the
common paired Brake/Yield reserve, recovered connectors and paid transfers.
The sampled soft E row uses the frozen current-state offset `-G(q) dot qdot`;
its torque-affine coefficient remains `qdot`, while finite-difference prefix
sensitivities include endpoint-potential changes. Raw guards remain before QP,
physical zero floors remain fixed and the shaped threshold is separate.
Accounting mode, gravity reference/model and mapped human body/local point must
bind every snapshot/cache/route identity. No certificate crosses these modes.

Each prediction uses its own declared conservative model; independent truth
verification uses the actual compiled plant. This study assumes independently
known model gravity. It supplies no blanket guarantee for unknown gravity or
estimated human force. Contact/constraint derivative limitations, empirical
reserve margins and finite native-node/intersample limitations remain explicit.

The numerical diagnostic `sum(dt*G(q_start)dot qdot)-sum(delta_U_g)` is retained.
It measures the difference between left-rate quadrature and actual potential
increments; it is not silently cancelled, reimbursed again, or labeled physical
dissipation. Mechanical/contact integration residuals remain separate evidence.

## Paired old-trace diagnostic (not a new controlled run)

`results/stage11_gravity_proximal_20261119/paired_archived_nominal30/` reaccounts
the exact accepted Stage10 first30s, using120,000 archived native steps and the
next actual pose's potential as each endpoint. It does not run or accept a new
QP, supervisor, backup or live trajectory.

| Quantity | Exact archived-trace diagnostic |
|---|---:|
| Old available start / peak / end |3 /8 /1.213828654J|
| New gravity-settled shadow start / peak / end |3 /3 /1.981944231J|
| Actual actuator work |1.01797043059J|
| Signed total potential change |−0.0000853387893J|
| Residual actuator debit |1.01805576938J|
| Old / new upper spill |0.768200915 /0J|
| New residual raw rate range |0.03373165–0.03423230W|
| New shadow closure / cap-history identity error |9.42e−14 /1.12e−13J|

BH stays8mJ, and human work, transfers and dissipation credits are exactly zero
on that nominal interval. The potential varies6.400848558J peak-to-peak while
the gravity-settled permission bank declines by the actual residual debit.
Only the separately executed new-mode trajectory can establish its applied
QP/guard/continuation behavior.

## Executed new-mode first30s

The separate uninterrupted controlled-entry mission now supplies that check:
`continuous_gravity_link4`, actual23.180–53.180s,120,000 native steps. Its actual
new bank is3→1.981944230620317J with zero upper spill; H is exactly8mJ.
The independent chronological reconstruction differs by at most1.64e−14J.
The actual q, qdot, applied torque, Pa, human force and task force arrays are
**bitwise identical** to the accepted Stage10 first30s. This verifies unchanged
nominal physical behavior, rather than inferring it from an account shadow.
The old-account curve on the new trace is explicitly a diagnostic shadow.

On this same interval Pa ranges−.6233270…+.6826581W, while the actual settled
residual `(Wa−deltaUg)/dt` ranges.03373165….03423230W. The conservative potential
still varies6.400848558J peak-to-peak. Instantaneous `Pa−G(q)dotq` is
.03372069….03422393W, and
`sum(dt*G(q)dotq)−sum(deltaUg)=−4.18807759e−5J`. The endpoint difference is the
actual ledger increment; this measured quadrature discrepancy is neither
cancelled nor counted as dissipation credit.

The first30 nominal native normal-force error against the constant10N target
has RMS.00950106N and peak absolute.01432677N. The task material-point XY spans
200.075324×200.053811mm. Its contact-point speed is20.940361–20.964599mm/s;
this is explicitly distinct from the true TCP Jacobian speed used for the
active QP/progress metric.

The milestone artifacts are `actual_nominal30_comparison/{summary.json,
gravity_actual_nominal.png}` in the Stage11 results root. Their source hash
names the captured30s checkpoint. The final report additionally references
the immutable completed-run comparison and full native audit.
