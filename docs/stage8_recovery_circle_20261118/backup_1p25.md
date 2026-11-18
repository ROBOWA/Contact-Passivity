# Why the 25 mm strong push used fallback before the human guard

This is a diagnostic of
`results/stage8_recovery_circle_20261118/continuous_enlarged_1p25_attempt2`,
not an argument to relax a limit or modify the accepted controller.
The 25 mm circle's nominal lap passes, but its integrated strong push first
enters Brake because its proposed **joint successor continuation** cannot be
verified, before a raw human-budget guard. The event is reported as
`qp_solved_rejected`, not QP infeasibility or numerical solver failure.

Causal reconstruction from the run's original initial state reproduces all
**68,560 prior native q/v states bit-for-bit**, with zero nominal requested-torque
error. At **29.838 s** the actual available balances are
`[1.6932238390389784, 0.0017066012824657644]` J, while raw thresholds are
`[0.14287045035640655, 0.0012361232443344329]` J. Margins are therefore
`[1.5503533886825718, 0.0004704780381313315]` J: **neither raw guard fires**.
The shaped H threshold is 0.001153640 J. Immutable already-queued packets are
recovered by their send-order identifiers and later recorded receipt, rather
than by future realized physical state.

All ten proposed QPs for 29.838–29.847 s solve and pass the original-model native
prefix checks; maximum correction is **0.324484240 Nm**. The resulting unissued
candidate successor is at **29.848 s**. Its common policy first propagates the
original one held 1 ms command, then the unchanged **80 ms joint quintic
inverse-dynamics Brake**, with actual amplitude/slew processing. This is the
same finite common policy family used for both accounts.

At its expected strict-Yield handoff, **29.929 s**, the largest joint speed is
**0.048161449 rad/s (joint 5)**, exceeding the declared stopped-entry membership
limit **0.030 rad/s**. The terminal point speed is only 0.737478 mm/s; the joint
membership check still applies. This is distinct from the global 2 rad/s physical
joint-speed bound. Source joint-5 velocity at the rejected successor is
+0.325017 rad/s; it crosses to -0.048161 rad/s by the stop endpoint, while the
prescribed terminal reference velocity is +0.000431 rad/s. Eleven of 81
held/Brake commands are slew-limited. The largest requested/applied gap is
**4.517555 Nm** at 29.903 s (joint 4); original slew bounds remain effective.
The coupled, actually applied dynamics therefore do not achieve the prescribed
stop within this fixed family's horizon. No ideal velocity is installed.

The immediate physical transition is visible in the saved native trace: the
sphere/table contact opens at **29.902750 s** and returns at **29.905500 s**
(11 zero-force native samples, **2.75 ms**). Read-only FK/contact re-evaluation of
the saved pre-step poses gives clearance -0.205 micrometres/contact count 1,
then +0.261 micrometres/contact count 0, and recontact at -0.158 micrometres.
Contact force changes from 7.080397 N to zero. At the next fast command,
29.903 s, inverse dynamics requests a joint-4 change of **+4.767555 Nm**, while
actual slew permits **+0.250000 Nm**; joint 5 requests +1.337628 Nm versus
+0.200000 Nm applied. The known spring-hand force changes smoothly by only
about 0.002 N across this interval. Loss of the native contact constraint and
the resulting actuator-limited transient coincide with the sharp reference
tracking departure and final velocity reversal. This is a causal trace
diagnosis, not an ablation that removes contact or changes the stopping law.

The first failure is exactly
`pre_continued_push_brake -> brake_handoff_not_stopped`, with the same timestamp
and floating-point speed as the original attempt. No Yield portion of that
proposed tail is certified. During the rejected Brake, contact force peaks at
**7.080397 N**, both balances remain positive
(minima **1.696872450 / 0.001572096271 J**), and positive human work is
0.108965 mJ, separately accounted during Brake. These facts do not override the
failed terminal membership test.

The actual supervisor instead immediately dispatches the already verified
stored suffix from the unchanged 29.838 s state. It reaches strict fixed Yield
at **29.919 s**, with largest actual joint speed **0.004530146 rad/s**. The
rejected candidate is never dispatched; the causal diagnostic leaves its source
state unchanged. This demonstrates rejection and valid fallback, **not the
requested strong H-guard sequence**. It establishes failure of the selected
80 ms stopping family from this candidate successor, not physical impossibility
or the absence of every other admissible policy. The 25 mm attempt and its paid
recovery remain preserved while a still-enlarged nearby geometry is evaluated
without changing the policies, hard constraints or individual force templates.

Artifacts:

- `results/stage8_recovery_circle_20261118/backup_diagnostic_1p25_verified/summary.json`
- `tail_summaries.json`, `tail_00_native_trace.npz`, `tail_00_commands.npz`
- `actual_source_anchor.npz`, `candidate_commands.npz`, `candidate_rows.json`,
  `contact_transition.json`
- `rejected_brake.png`: actual/reference joint-5 velocity, torque-processing gap,
  human balance and contact force, using raw native data without filtering.
- Compact committed metadata: `evidence/backup_diagnostic_1p25.json`.

Reproduce from the worktree:

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.stage8_backup_diagnostic --source results/stage8_recovery_circle_20261118/continuous_enlarged_1p25_attempt2 --out results/NEW_backup_diagnostic
$PY -m kuka_table_sim.stage8_backup_plot --results results/NEW_backup_diagnostic --out results/NEW_backup_diagnostic/rejected_brake.png
```

Diagnostic replay takes 10.24 s wall time; no realtime claim follows. An earlier
`backup_diagnostic_1p25` attempt has correct trace/failure but aliased mutable
native data in its **initial** q/v/a summary. The `_verified` directory fixes that
reporting-only bug by copying initial arrays before final-state evaluation;
all traces and reproduced failure remain identical. Use `_verified` metadata.
