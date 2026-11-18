# Stage 4A measured-state recovery reference

`kuka_table_sim/recover_reference.py` is an opt-in reference adapter. It does not
implement energy admission, tank transfer, supervisor transitions, or a passivity
proof. The accepted legacy circular and reciprocating modes remain available.
No force, impedance, posture, or controller gain is tuned here.

## API and physical execution

```python
from kuka_table_sim.recover_reference import (
    RecoveryConfig, RecoverCircularForceController, tcp_kinematics,
)

recover = RecoverCircularForceController.from_controller(
    previous_circle_controller, consistent_actual_data,
    config=RecoveryConfig(connector_duration_s=1.2, force_ramp_s=1.2),
    contact_present=None,  # or explicitly false when contact is absent
)
```

`consistent_actual_data.qacc` must describe the previous **actually applied**
held command with the independently known current human channel and native
contact dynamics. `mj_step1` on fresh cloned data does not populate this
acceleration. Evaluate that held physical state before calling the controller;
do not substitute the future nominal command or a modeled future contact force.
`tcp_kinematics` returns `x`, `J qdot`, and `J qacc + Jdot qdot` without modifying
native data. An independently evaluated `(x,v,a)` can also be supplied through
`entry_kinematics` when creating the adapter.

The adapter calls the existing operational-space, force-feedback, gravity/bias,
orientation, and null-posture torque algebra. Its inherited amplitude clipping
is unchanged. The external actual torque/slew processing, two-account nonlinear
verifier, and valid successor continuation are still required. A smooth
reference does not imply continuous applied torque or measured motion.

## Reference, phase, and force continuity

When table contact is absent, `NormalApproach` first holds/stops planar motion
with a measured-state quintic and uses a separate existing normal descent
trajectory. Circle phase remains frozen. Confirmed measured contact starts the
`Connector` from the actual touchdown TCP position, velocity, and acceleration;
no pose or velocity is imposed on the plant.

For an endpoint phase `phi`, rate `nu`, and acceleration `alpha`, the exact
circle endpoint jet is

```
x = origin + R (radial(phi) - e1)
v = R nu tangent(phi)
a = R (alpha tangent(phi) - nu**2 radial(phi))
```

The Cartesian quintic matches both full endpoint jets. During `Connector`, the
phase quintic is a schedule; the Cartesian curve need not lie on the circle.
After the endpoint, phase continues as
`phi + nu dt + alpha dt**2/2`, inheriting rate and acceleration exactly.
Defaults are `nu=2*pi/period` and `alpha=0`, so Track continues at nominal speed
without restarting the legacy elapsed-time entry clock. A supplied nonzero
constant `alpha` is an explicit finite-horizon continuation, not an indefinite
speed or feasibility guarantee.

The normal position-to-force weight is smootherstep of a linear transition
over `normal_blend_s`. A separate quintic force target starts at nonnegative
measured normal force with declared zero initial target derivatives, then
matches the phase-modulated nominal force's value, first derivative, and second
derivative at its endpoint. Measured force need not equal this target.
In Track, the normal channel is force-controlled: the retained plane height is
not a requirement of exact normal position tracking or zero contact compression.

Stale `f_int`, `tan_int`, and `rot_int` are explicitly cleared on recovery
creation and on contact acquisition; their integrator scale/taper state is
reinitialized. This is controller state handling, not an energy/account reset.
The existing conditional integration and saturation/intervention anti-windup
remain active. An initial force dip or torque-limited transient must be reported.
Contact loss or normal-approach timeout raises to the external supervisor;
the adapter does not silently resume Track or select a fallback.

## Handoff tolerances declared from accepted nominal evidence

Source: `results/stage2-circle-20261118/matched/circle_control.npz` and
`summary.json`, also checked against the mild-mismatch counterpart. On the
saved steady interval 15.207–27.204 s (11,998 control samples):

| Quantity | RMS | Maximum |
| --- | ---: | ---: |
| Planar position error | 1.58545 mm | 1.87217 mm |
| Planar velocity error | 1.66020 mm/s | 1.97213 mm/s |
| Planar acceleration error, centered finite difference of saved velocity | 1.73928 mm/s² | 2.12827 mm/s² |
| Measured normal force target error | 0.00481808 N | 0.00910563 N |

Recommended empirical rejoin check, declared before evaluating a corrected
recovery plan: for a continuous 100 ms window, planar position error <=5 mm,
planar velocity error <=3 mm/s, planar acceleration error <=0.01 m/s², and
absolute measured normal force target error <=0.25 N, with contact confirmed,
phase rate/acceleration inherited, all actual hard constraints and both account
floors satisfied, and a valid verified common continuation. The 5 mm position
and 0.25 N force limits retain the accepted baseline's existing checks. The
velocity and acceleration limits are explicit empirical headroom above the
measured baseline maxima. The baseline acceleration diagnostic is a centered
finite difference, not a continuous-time derivative certificate; the recovery
runner should log the native measured acceleration separately.

These thresholds are recommendations to the integration runner, not a new
controller tuning or proof. Merely reaching the analytic connector endpoint or
switching the reference label to Track does not constitute successful rejoin.

## Preserved probe2 diagnosis

`results/stage4a-recovery-probe2-20261118/recovery_plan.json` preserves a genuine
ordinary-Yield seed and a native hard-checked planned route, but is **not a
measured-jet rejoin certificate**. Its initial runner helper restored fresh data
and called only `mj_step1`, leaving `qacc` unevaluated at connector creation.
At 14.120 s, position and velocity match the reference start; native measured
acceleration is `[0.05301296,-0.07929118,0.09004075]` m/s² whereas the old
reference starts at `[0.00639535,-0.00137244,0.00381261]` m/s². The latter must
not be called the actual acceleration jet. The corrected runner must evaluate
the previous actual held command before creating a recovery reference.

The saved connector spans 14.120–15.320 s (1.200 s). At its endpoint, planar
position, velocity, and acceleration errors are approximately 1.138 mm,
13.816 mm/s, and 0.05717 m/s² respectively. In its final 100 ms saved Track
segment, planar position RMS is 2.622 mm, velocity RMS 6.753 mm/s, and
acceleration RMS 0.03807 m/s². These velocity/acceleration errors fail the
recommended rejoin check. Normal force target ranges 0–9.745 N, but actual
recovery normal force is absent from this saved plan; the seed's physical log
ends before recovery. Actual force dip/range/duration cannot be inferred from
the target or kinematics. Preserve this gap until a corrected runner saves
the native force trace. No additional simulation was run for this diagnosis.

## Focused verification

```
python -m pytest -q tests/test_recover_reference.py tests/test_circular_reference_stage2.py
```

The tests cover exact endpoint chain-rule jets, phase continuation, C2 force
target derivatives, opt-in state preservation, nonzero held-command native
acceleration, and true saved touchdown jets. They validate the reference
interface; integrated physical rejoin and paid-recovery admission are separate.

## Corrected paid pilot: independently read saved evidence

The current audited pilot is
`results/stage4a-paid-rejoin-pilot-20261118/`; compact metrics and source hashes
are in [`../stage4a_reference/evidence.json`](../stage4a_reference/evidence.json).
This is a successful finite deterministic pilot, not final acceptance of every
Stage 4 case or a continuous-time invariance/tracking proof. No simulation was
rerun for this independent audit.

The corrected native held-command entry at 15.310 s matches all three
reference start jets exactly, including acceleration. The 1.2 s connector ends
at 16.510 s. Reconstructed Cartesian polynomial versus exact circle endpoint
errors are below `4.4e-16` in their respective units. The C2 force target starts
at `(3.1404160 N, 0 N/s, 0 N/s²)` and ends at
`(9.7408230 N, -0.1582179 N/s, 0.2842194 N/s²)`; polynomial and continuing
phase-modulated target agree to `2.4e-13` or better. These are reference facts,
not claims that measured force or acceleration follows them exactly.

Physical supervisor handoff occurs at 16.999 s, 0.489 s after the reference
first reaches the circle. The preceding continuous 100 ms window has 101
native evaluated samples. Maximum errors are 2.33206 mm planar position,
1.41768 mm/s three-dimensional velocity, 0.00996648 m/s² three-dimensional
acceleration, and 0.0137347 N native normal force target error, satisfying the
previously declared limits. Phase continues at 1.047197551 rad/s and zero
acceleration across the supervisor transition, with 0.001047197551 rad per
fast tick and no phase reset. Tick `phase` is the pre-command controller state;
its `actual_*`/`reference_*` jets describe the end of that tick (`t_s+1 ms`).
This logging offset must not be mistaken for a phase discontinuity.

The Recover transient visibly unloads the table. Native normal force during
the connector ranges **0–11.05187 N**; it is exactly zero from
15.330–15.443 s (0.113 s), below 1 N for 0.125 s, and below 9 N for 0.864 s.
The controller's delayed FT contact logic does not imply uninterrupted native
contact. This transient does not meet the final handoff tolerances and remains
part of Recover. The subsequent capture interval has native force
9.68462–9.76480 N. Native task force is distinguished from the controller's
time-aligned FT estimate and from the commanded target.

There are 120 paid jumps totaling 0.04777692642920336 J. Each occurs with the
known **human** contact channel inactive; this condition does not mean tool/table
contact is absent. The maximum jump sum error is `3.56e-15 J`. Human work is
exactly zero, and the human budget rises from 0.00222307357 to 0.05 J solely
through the paid jumps. Controller available balance goes from 19.00865667 to
19.67102951 J, with minimum 18.70023820 J. Its net gain is explained by actual
negative actuator work `-0.71014977 J` less the paid refill; both physical
dissipation credits and upper spill are zero. The native ledger closure error
is at most `2.24e-13 J`; independently integrating recorded floating timestamps
leaves at most `4.5e-12 J`. This recovery of actual actuator work is not an
elastic-storage or numerical dissipation credit.

Executed and planned time, joint state, actual torque, native task/human force,
and actuator/human power arrays match exactly in this deterministic pilot.
This supports this saved route's reproducibility, not arbitrary human behavior
or untested recontact/funding scenarios. The focused reference plus existing
circle suite currently reports **15 passed**.
