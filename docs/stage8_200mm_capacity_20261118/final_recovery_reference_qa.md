# Final Recover reference and actual handoff QA

Saved-data/pure-reference audit of
`capacity8_yield_brake_attempt2`: **12/12 checks pass**. No simulation, dynamics
replay, model/data creation, controller change or video rebuild is performed.
All **19,228** saved planned native timestamps, q, qvel and actual torque samples
are byte-identical to the applied uninterrupted run.

Recover starts at **64.963 s**. The measured-jet connector starts at **66.681 s**;
its Cartesian, phase and force polynomial endpoints join the steady 100 mm
radius / 30 s circle at **67.881 s**. The first logged reference `Track` status
is 67.882 s; the supervisor correctly remains `Recover` until actual capture
and hands off at **68.463 s**. The same reference clock continues across that
mode handoff; the QP limiter remains active and is not reinitialized.

The connector starts at the logged actual x/v/a, with entry errors exactly zero.
Its endpoint polynomial matches the circle's x/v/a to at most **4.23e-16**
(m, m/s, m/s² respectively). This includes the **nonzero circular curvature**:
nominal speed is **20.943951 mm/s**, centripetal acceleration **4.386491 mm/s²**,
and phase rate **0.209439510 rad/s**. Velocity/acceleration maxima of the
prescribed connector, evaluated at polynomial stationary roots and endpoints,
are **24.209951 mm/s** and **0.053056065 m/s²** for speed and acceleration.
These are prescribed-reference bounds, not physical trajectory guarantees.

The active C2 force ramp starts from **1.013967471 N**, with zero initial slope
and curvature. This value is inferred from the first saved target and agrees
with the prior native contact force within 5e-15 N. At the circle/force join,
target force is **9.704327864 N**, slope **0.010634058 N/s**, curvature
**0.012969631 N/s²**. The actual force-polynomial endpoint matches the nominal
value/slope/curvature to **2.28e-13** maximum error. The prescribed ramp reaches at most 13.574522 N/s rate and
34.828706 N/s² absolute curvature; these are target-curve values only.
All saved reference x/v/a
samples reconstruct within 9.12e-15, and force targets within 3.89e-13 N.

Actual post-step capture first becomes continuously good at **68.329 s** and
satisfies the unchanged **100 ms** window at **68.429 s**; it remains good through
actual handoff at 68.463 s, totaling **134 ms / 135 samples**.

| Actual capture metric | Maximum through handoff | Existing tolerance |
|---|---:|---:|
| XY position error | 1.221939 mm | 5 mm |
| Velocity error | 2.998987 mm/s | 3 mm/s |
| Acceleration error | 0.006813437 m/s² | 0.010 m/s² |
| Normal-force error | 0.014602094 N | 0.25 N |

At actual handoff, measured force is **9.698093321 N** versus reference
**9.712695415 N**; reference slope is **0.018084802 N/s**. The raw logged 1 ms
backward force difference is **0.010804948 N/s**. This is a discrete measured
slope, not a smooth physical-contact claim. The largest actual torque changes
at Recover entry, contact connector activation, circle join and supervisor
handoff are respectively **7.11e-15, 0.300000, 0.002054 and 0.001880 Nm**.
All actual joint slews obey the unchanged limits; maxima on joints 2/4 reach
300/250 Nm/s without exceeding their allowed processing tolerance.

Clock alignment matters: detail-row actual/reference/force measurements are
at `t_s + 1 ms`, while phase/mode stamps refer to the pre-step fast tick.
C2 is asserted for the measured-jet connector and active force ramp into their
circular endpoints. Contact activation initializes from actual state/measured
force; global smoothness across the previously inactive contact branch is not
asserted. Native contact, measured qacc and force can be nonsmooth, and finite
native checks do not imply continuous invariance.

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage8_final_recovery_qa --run results/stage8_200mm_capacity_20261118/capacity8_yield_brake_attempt2 --out results/NEW_final_recovery_reference_qa.json
```

Full numerical evidence:
`results/stage8_200mm_capacity_20261118/final_recovery_reference_qa.json`, with a
committed copy in the adjacent `evidence/` directory. The saved earlier 11-check
and pre-bound versions are superseded by this 12-check polynomial-extrema audit.
