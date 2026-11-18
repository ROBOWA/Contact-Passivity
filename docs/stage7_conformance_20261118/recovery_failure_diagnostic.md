# Unissued NormalApproach failure after the corrected raw H guard

The second unchanged-scenario attempt is preserved at
`results/stage7_conformance_20261118/continuous_guard_ordered/`. It reaches the
correct H guard and verified ordinary Yield, but its unissued recovery proposal
fails; it is not an accepted Stage7 full demonstration.

Independent canonical reproduction:
`results/stage7_conformance_20261118/recovery_failure_diagnostic_verified/`.
Read `diagnosis.json` for the concise conclusion; `summary.json` retains all
raw reconstruction/capture records. Its inherited `first_failure` field refers
to **history reconstruction** (none); `reproduced_error` is the actual private
Recover proposal failure.

**64,852 actual past native steps** reconstruct all recorded q/v bitwise and
all causal nominal requests with error **exactly zero**. Actual physical end
state is **28.213 s**, ordinary Yield. Full controller/FT memory is reconstructed;
no q/velocity/energy reset is made. Only the component supervisor's ordinary
Yield mode/config/thresholds are initialized from those records; the full packet
queue is not claimed restored. Paid contact history is independently rebuilt
from the known structured program, with **0.363 s** continuous clearance and
`dwell_ready=true`, exceeding the unchanged 0.3 s requirement.

The unchanged `prepare_recovery` proposal rejects at **29.411 s**,
`NormalApproach`. Its failed FastSnapshot SHA256 is exactly
`23caf3769067840a1e50e871d06a7dc57a3a2995eb8c51d2656914dee9112c54`,
matching the original attempt. Both original-model and intentionally biased
predictor reject the 15 N upper force constraint:

| Quantity | Reproduced value |
|---|---|
| Original native force samples | **[0, 0, 0, 35.32460833472528] N** |
| Predictor peak | **33.650471061739935 N** |
| Original limiting row | `force_upper_N:3`, raw violation **20.324608334725283 N** |
| Pre-step sphere/plane clearance | **42.7311 micrometres** |
| Actual tool normal velocity | **-0.0692220 m/s** |
| Normal-reference velocity | **-0.00135782 m/s** |
| Requested vs processed torque difference | Peak **29.3492 Nm**; original slew/amplitude processing retained |
| Available banks before failed step | **1.9965954 / 0.002303025 J**, both positive |
| Human force | **0 N** |
| Candidate/QP calls during proposal | **0** |

The rejection is an observed native impact/tracking overshoot of this nominal
NormalApproach family from the new seed. It is not energy exhaustion, a paid
jump, a human-row eligibility decision, a shaping-rate update, or a solver
nonconvergence. The initial contact-history/dwell conditions are valid. No
remaining targeted Eq10-inactive/Eq18 activation error is evidenced by this
failed private prefix: no QP is called before the force rejection.

The exact rejected native traces, pre-step plant/controller snapshots, commands,
geometry/reference measurements and source hashes are saved in `truth/` and
`predictor/`. The actual source remains unchanged; no failed step is dispatched.
This identifies a limit of the existing finite nominal approach admission, not
proof that every physically possible recovery policy fails. A general approach
law/governor correction would require a broader design decision beyond these
two manuscript fixes. No force limit, actuator processing, gain, reference,
timing, tank or other scenario parameter was retuned.

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage7_recovery_probe \
  --source results/stage7_conformance_20261118/continuous_guard_ordered \
  --out results/NEW_stage7_recovery_diagnostic
```

The clean reproduction took **8.16 s**. The earlier diagnostic folder records
only a reporting-helper API error (`Trajectory1D` is callable, not `.eval`);
the verified folder preserves the successful complete diagnosis. All prior
attempts and accepted Stage5/6 outputs remain untouched.

A further **read-only** nominal-controller evaluation from the captured pre-step
memory is in `nominal_reference_check.json`. The normal/planar reference's
position, velocity and acceleration match the declared actual recovery-entry
jet with **zero error in all three**. At the failing sample, desired velocity
is approximately `[0,0,-0.00135782] m/s`, while actual TCP velocity is
`[0.127237,-0.068647,-0.069222] m/s`; orientation error is 0.019094 rad. Thus the
entry polynomial/clock construction is not shown wrong by this case. The
finite tracking/actuator/contact transient exceeds the original physical
admission envelope; no ablation or broader approach-policy change was made.

`second_attempt_evidence.json` runs the 42-gate reader on the preserved second
attempt. It correctly remains **not accepted**: no rejected-QP proposal remains,
H-guard ordering is corrected, and there are **no observed conformance formula
violations**, but Recover→Track and later E/TerminalYield are unobserved. Those
coverage gates are false, not vacuously passed. The unissued 29.411 s force
violation is distinct from the actual physical stop at 28.213 s in valid Yield.
