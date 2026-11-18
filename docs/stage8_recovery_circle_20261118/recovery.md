# Exact-state recovery repair

Baseline: accepted Stage 7 source `0c38678d3ec6ef123cb07c87b8a21fac6267b068`.
This independent component test begins at the **actually reached ordinary-Yield
endpoint, 28.213 s**. It does not insert that state into the new continuous run.
The physical q/v/native state and controller/FT memory were reconstructed from
64,852 archived native steps, bit-for-bit, with **zero requested-torque error**.
Actual banks are `[1.8452943200363134, 0.0023030249393833375]` J; actual previous
actuator torque is retained. The event journal restores the guard, shaped
thresholds, clocks and human anchor program. All 1,621 reserve packets have
arrived; the pending reserve queue is empty. The remaining 181 ms fixed-piY
continuation through 28.394 s is freshly verified, not asserted to be an opaque
archived certificate. The archive preserves exact raw thresholds; separate
pre-eta-addition reserve IEEE bits are unavailable and are labeled inverse
arithmetic reconstruction. See `anchor_reconstruction.json`.

## Before: physical actuator handoff defect

The archived reference remains selectable as `recovery_policy='legacy'`. Its
unissued NormalApproach is reproduced at the exact same failing snapshot SHA256
`23caf3769067840a1e50e871d06a7dc57a3a2995eb8c51d2656914dee9112c54`.
The actual run ended at 28.213 s; the failed **29.411 s step is a private proposal,
not an executed collision**.

Following the genuine refill waiting prefix, both approaches start at 29.274 s,
1.312519 mm above the sphere/table plane, with essentially zero actual linear
velocity and acceleration. The Cartesian entry reference jet is exact. The
legacy adapter nevertheless immediately restores the old orientation and
null-posture targets after fixed Yield: entry orientation error is 0.0288663 rad,
and the largest requested joint-torque jump is 21.408498 Nm. Original slew
processing allows only a 0.3 Nm largest first-step change. During this private
approach the largest request/applied gap reaches 43.851945 Nm at 29.363 s;
at the rejecting step it is 29.349225 Nm. This diagnoses the **combined
orientation/posture handoff**, not an isolated ablation of either contribution.

The table normal is world +z. Positive measured F_n is the upward table force
on the robot (compression magnitude); negative normal velocity approaches the
table. Signed clearance is sphere-centre distance above the actual top plane
minus the 9 mm sphere radius, so negative values denote soft-contact overlap.

At 29.411 s, signed sphere/table clearance is still **+42.7311 micrometres**,
but actual TCP normal velocity is **-69.2220 mm/s**, versus the reference
**-1.35782 mm/s**. Actual normal acceleration is -0.186296 m/s² versus the
reference -0.0168895 m/s². First nonzero native contact force occurs at
29.411750 s (fourth 0.25 ms native sample): **35.324608 N**, violating the
unchanged **15 N** cap. Its independent predictor also rejects (33.650471 N).
This is a contact/actuator prefix failure, not an energy shortage or QP solver
failure; no recovery payment or failed command was dispatched.

## After: explicit C2 capture, then slow final approach

The opted-in `verified_capture` policy uses a deterministic bounded candidate
set `(pose_capture_s, approach_speed_scale) = (0.6,0.4), (1.0,0.4), (1.0,0.2)`.
The **first candidate passes**. Each is constructed on a fresh owned private
plant/controller/ledger graph. All original native physical prefixes, mismatch
predictor checks, normal approach, force ramp, connector, measured capture,
subsequent Track, and the common Brake/fixed-Yield successor are verified before
returning it. Rejected candidates never mutate live state or pay energy. The
paid callback additionally checks post-jump balances, entire recovery funding,
raw guards and sampled QP rows; the physical runner checks the actual shaped
threshold stream before dispatch. Search does not suppress the supervisor.

For 0.6 s, the quaternion orientation target follows shortest-geodesic slerp and
the null-posture target follows a linear path, both with scalar
`w(u)=10u^3-15u^4+6u^5`, `u=clip((t-t0)/0.6,0,1)`.
They start at the measured pose/posture and end at the original targets with
zero first and second parameter derivatives. The translational reference is
a measured-jet Cartesian quintic to a stopped point, then a C2 joined normal
descent at 0.4 times the original reference speed (**2 mm/s final creep**).
No physical state is set by these targets. The exact audited entry is at rest;
this does not assert arbitrary moving angular-state bumplessness.

The first recovery torque equals the actual bias hold within 4.48e-14 Nm.
First nonzero native contact is at **30.761000 s**, **1.018586 N**. Pre-fast-step
actual normal velocity is **-1.998934 mm/s**, reference **-2.000000 mm/s**;
the native endpoint kinematic velocity at that sample is -1.960904 mm/s.
The small negative pre-fast clearance is -0.0891 micrometres, consistent with
native soft contact. The first stable contact/connector switch is 30.816 s.
The existing normal blend lasts 0.1 s; the C2 force ramp and Cartesian connector
both last 1.2 s, starting from measured contact force and the actual x/v/a.
The existing circle-chain-rule and C2 force target endpoint derivatives remain
in effect. No force/controller integral is silently carried from stale Track.

The complete privately verified and then **actually applied paid recovery** has:

| Quantity | Measured result |
|---|---:|
| Maximum native contact force, complete approach/ramp/Track | 10.142991700 N |
| Force cap margin | 4.857008300 N |
| Planned measured 100 ms capture ready | 32.487 s |
| Actual supervisor Track handoff | 32.574 s |
| Applied Track continues through | 32.687 s |
| Paid transfer | 3.196975061 mJ, 107 increments |
| Transfers during human contact | 0 |
| Minimum actual b_E / B_H | 1.842095938 / 0.002303024939 J |
| Final actual b_E / B_H | 2.423932683 / 0.005500000 J |
| Maximum ledger closure residual | 3.42e-14 J |
| Maximum transfer-jump sum error | 2.22e-16 J |
| Largest nominal request/applied processing gap | 0.648659 Nm |
| Whole component wall time | 77.46 s |

The controller balance can rise during this finite transient because of actual
signed actuator work; there are no credits, resets or injected energy. Do not
interpret transient rise as the steady circular cycle slope. Requested versus
applied torque must be read from `plan.json` fast rows: the native held-command
observer's `tau_requested` field identifies the actual held command during
replay and cannot establish equality with the unsaturated controller request.
Maximum actual fast joint slews include the original 300/250 Nm/s bounds;
those bounds are met, not relaxed. All actual torque magnitudes remain within
original limits, and the joint successor includes the original held delay,
Brake and fixed piY continuation. The future continuation uses the declared
known-input finite fixture; no indefinite or arbitrary-force guarantee follows.

## Evidence and reproduction

From the worktree, with `PY=/Users/carl/code/contactPassivity/.venv/bin/python`:

```sh
$PY -m kuka_table_sim.stage7_recovery_probe --source results/stage7_conformance_20261118/continuous_guard_ordered --out results/NEW_legacy_reproduction
$PY -m kuka_table_sim.stage8_recovery_probe --anchor results/NEW_legacy_reproduction/actual_end_anchor.npz --out results/NEW_exact_paid_recovery
$PY -m kuka_table_sim.stage8_recovery_diagnostics --anchor results/NEW_legacy_reproduction/actual_end_anchor.npz --out results/NEW_contact_history
$PY -m kuka_table_sim.stage8_recovery_contact_plot --results results/NEW_contact_history --out results/NEW_contact_history/contact_reacquisition.png
$PY -m pytest tests/test_stage8_recovery_reference.py tests/test_stage8_contracts.py tests/test_recover_reference.py tests/test_demo_recovery.py -q
```

The focused command passed **51 tests in 0.63 s** at this milestone. Reference
checks exercise actual measured-jet preservation, C2 normal capture/descent
transition and unchanged connector/force derivative identities. Transaction
checks force all three native candidates to reject and confirm no changes to
plant, controller, banks, contact/payment clocks or supervisor queue. An
independent full-plan transaction uses the exact endpoint journal and SHA256
fingerprints including model/integrator/actuator/ledger/work/queues/history:
**before and after are identical**,
`7848eba0bb0d12153aaebd48f6ae5758c9c07be88ae7968fe64d1500edd6fab8`.
The observed successful search did not advance any actual row or pay anything.

Actual local outputs (the `results/` directory is intentionally not in Git):

- `results/stage8_recovery_circle_20261118/recovery_baseline/`: exact old rejection.
- `results/stage8_recovery_circle_20261118/recovery_exact_applied/`: summary,
  plan/force and controller history, raw `physical_log.npz`, resolved verified
  trace, all payments, guard/activation events and applied batch records.
- `results/stage8_recovery_circle_20261118/recovery_contact_history_verified/`:
  old/new `fast_history.json`, `native_trace.npz`, first-touch summaries and
  `contact_reacquisition.png` (raw curves, no smoothing).
- Compact committed summaries: `evidence/recovery_exact_applied.json` and
  `evidence/recovery_contact_history.json` next to this document.

The original Stage 5/6/7 directories are unchanged. This exact-state component
pass is separate from, and precedes, the enlarged uninterrupted demonstration.
Native dissipation remains uncertified/zero credited; continuous intersample,
uniform uncertainty/asynchronous margin and realtime guarantees remain deferred.
