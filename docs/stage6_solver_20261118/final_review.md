# Stage 6 final independent acceptance review

Read-only review of saved Stage6 evidence and the preserved formulation
crosswalk. No solver/controller/test change, simulation rerun or media rebuild
was performed for this review. The report being reviewed is
`results/stage6_solver_20261118/continuous_default_repaired_evidence.json`.
Its 31 recorded gates all pass; this review does not independently create a
continuous-time, arbitrary-input or physical-world certificate.

## What the actual full run establishes

* One uninterrupted **53.821 s** native run, original initial accounts,
  configuration/reference/model bias and default runner rules. All 50 arrays
  retain the historical **204,840-native-row** common prefix through the source
  of the formerly rejected block. The first applied torque/work divergence is
  **63.210 s**, not 63.212 s: historical prospective failure rejected the whole
  proposal before application; numerical recovery admits that whole proposal.
  The historical accepted run and Stage5 artifacts remain independent records.
* E raw guard **63.2360000002 s** has previous actual mode **Track**, switches
  directly to Brake and permanently latches. Latest packet order **5123** was
  sampled/sent **63.230 s**, available/received **63.233 s**. Same-time actual
  balances are **[0.131466739932, 0.0055] J**, raw thresholds
  **[0.131741519908, 0.00115] J**; E is **274.780 microJ below** its raw guard.
  No solver-failure fallback precedes this guard.
* The guard occurs inside the already committed 63.230 s ten-step block:
  `pending_command=True`, scheduled phase Track. Brake mode/latch is immediate;
  already held commands and the unchanged modeled delay are still physically
  executed before the deceleration and strict fixed Yield at **63.321 s**.
  This is not a zero-latency actuator-stop claim. The numerical recovery for
  prospective **63.237 s** was precomputed in that same pre-guard block; it is
  not online QP execution while in Brake.
* Ordinary and terminal Yield use the same fixed policy ID/law. Same-entry
  removal-of-secondary-input vector-deflection comparisons are respectively
  **1.216096 mm** and **1.193213 mm**, above the declared 1 mm criterion.
  Ordinary maximum positive sampled pH is **2.0332e-11 W**, positive work
  **8.2516e-14 J**; terminal values are zero. This is a finite known-input
  movable-Yield check, not arbitrary-direction backdrivability.
* Minimum actual available controller/human balances are
  **0.0166756226663 / 0.00111240401007 J**; ledger closure max
  **9.0594e-14 J**. Native force range is **0..13.915098 N**, Track lower-force
  margin **0.158106 N**, maximum actuator utilization **0.16443**. Slew reaches
  its limit (300 Nm/s peak); apparent negative minimum margin ~1.14e-13 Nm/s is
  floating roundoff within the unchanged named tolerance, not unused margin.
* Terminal latch allows neither paid transfer nor task restart. A later human
  input can naturally increase BH under `BHdot=-pH`; that physical recharge is
  distinct from a prohibited paid refill or reset.

## Force-program and provenance qualifications

The three main episodes retain identical original absolute timing. The final
secondary observation push is defined by the **unchanged** source rule
`actual strict Yield entry + 0.5 s`; its realized onset therefore changes from
**63.791 to 63.821 s** because successful numerical continuation changes the
entry time. Both E guards occur before this secondary push. This is not a
force-parameter/timing-rule retune or an easing of E admission, but it is also
**not** identical absolute-world-time force arrays in the two runs. Reactive
spring/damper force can additionally change with actual robot state. The
reported comparison correctly exposes these differences.

A complete requested-actuator-queue snapshot is not independently journaled at
the E guard (`null` in the receipt). Recorded block/pending fields, realized
commands, frozen source and original prefix/joint-continuation proofs remain.
Do not claim independent reconstruction of an unarchived complete request
queue from this evidence reader alone.

The historical `source_base_commit` string in reused runner outputs is not the
new executed Stage6 source revision. The new source manifest/commit and exact
file hashes must remain the provenance authority, as already stated in the
Stage6 README. No local receipt of the PDF bytes is claimed; the supplied
transcription and PDF hash identify the normative source.

## Remainders that success does not remove

The Stage6 equation crosswalk still applies: literal Eq18 non-QP-entry raw
threshold initialization is absent; some inactive-port shaping histories can
request nonzero human slack; switching reserve names denote full current
pending-prefix/Brake/Yield coverage rather than separately established
immediate-Brake-only quantities everywhere. These were not repaired or hidden
by the solver-only change. Native contact/impact storage/dissipation is not
certified; physical credits remain zero. Uniform asynchrony, intersample
invariance, arbitrary recontact/force recursive feasibility, realtime and
indefinite terminal behavior remain deferred.

No additional blocker was found for the declared default finite full-run
acceptance. This does not assert equation-exact completion of all remaining
formulation details.
