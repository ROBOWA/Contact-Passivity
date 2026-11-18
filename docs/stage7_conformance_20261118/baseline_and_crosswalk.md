# Stage 7 frozen baseline probes and targeted conformance map

Baseline: `55de11b84fa8f727423e2bdb853dfa7142da9aa7`, the accepted Stage 6
solver-only result. Authoritative source is the user's supplied transcription,
attributed to PDF SHA256
`51b86ef9c1f60791f37c16ced8fe6a8581b17c507663c89645e5e624e49473fd`.
No receipt or local hash of PDF bytes is claimed.

## Before: both gaps reproduced without a physical rollout

`results/stage7_conformance_20261118/baseline_before/frozen_repository/` contains
all 76 tracked baseline package files exported with `git show`, independent of
live Stage 7 edits. `frozen_manifest.json` records their SHA256 values. Its asset
link points at unchanged accepted assets. No baseline file or accepted result
is overwritten. The probe initializes an existing model, evaluates local rows,
and solves algebraic QPs; **zero dynamics steps** are advanced. Supervisor
probes use explicit contract-only continuation verdicts, not fabricated robot
feasibility evidence.

```sh
/Users/carl/code/contactPassivity/.venv/bin/python results/stage7_conformance_20261118/baseline_before/reproduce_before.py
```

The driver exits successfully only when it reproduces the five expected
conformance failures below and six already-correct contracts. Raw details and
source hash are in `baseline_before/summary.json`.

| Frozen-baseline contract | Before | Actual observation |
|---|---|---|
| Absent human model, BH below shaped thetaH: inactive slack exactly zero | **FAIL** | A_H=0, modeled human power/rate=0, qvel=0, yet sigma_H=1.0000000033264411 |
| Empty structured CompositeHand, same condition | **FAIL** | Same unwanted slack |
| Prescribed direct force outside its declared activity window | **FAIL** | Same unwanted slack |
| Active spring contact with pH=0 and nonzero force retains human row | PASS | Activity true, force nonzero, human torque gradient nonzero |
| Active zero-force onset retains human row | PASS | Inclusive contact activity true, smooth window force exactly zero; row retained |
| No physical state advanced | PASS | Integration state unchanged; zero native steps |
| Initial first active QP initializes both shaped thresholds to raw | **FAIL** | Raw [0.101,0.00101] J; actual [0.0005,0.0001] J |
| New reserve packet while QP-active uses limiter, not reset | PASS | Increment [0.0005,0.0001] J |
| New raw reserve jump gives E priority and preempts QP | PASS | Brake, terminal latch, no QP |
| Ordinary Yield→Recover first QP initializes both thresholds | **FAIL** | Same old limited values rather than current raw |
| Recover→Track preserves shaping state | PASS | No reset |

The inactive slack above has the human row's shaping units; it is not an
energy debit. BH/thetaH are joules. At smooth onset, the sample's window branch
can be named `inactive` while the structured contact contract is active at the
inclusive endpoint. Therefore neither zero power/force nor that isolated
window label alone is a valid inactivity detector.

## Exact target mapping and caller coverage

| Requirement | Baseline location / bypass risk | Stage 7 contract |
|---|---|---|
| Active-branch Eq. (10), inactive slack zero | `dual_fast_step.py:FastReplay.local_power_rows` | Classify the current supported model activity; definitely inactive row is disabled and its slack omitted/pinned exactly zero. Do not infer from physical power/force. |
| Same rule for prescribed forces | `stage5_wrench.py:DirectFastReplay.local_power_rows` | Retain prescribed-input derivative `-fdot.v-f.a`; inclusive onset/transition stays active. World/body force semantics stay unchanged. |
| Exact lexicographic Eq. (14) | `dual_candidate_qp.py:solve_candidate`; `demo_qp.py:candidate`; `stage3_supervised_study.py:candidate`; `dual_candidate_study.py` | Propagate the explicit enabled-row mask, reduce only inactive auxiliary variables and restore reported inactive sigma as exactly zero. Preserve Stage 6 numerical recovery, all actual hard prefix/actuator rows, objective and physical tolerances. |
| Cheap zero-optimum paths | `continuous_demo.py:plan_prefix` and recovery/Track pre-dispatch checks; `stage5_applied.py:proposal` and zero checks; `recovery_study.py` | Disabled-row intercept zero permits the correct test, but active zero-power rows remain eligible constraints. Actual human debits and nonlinear/joint successor checks are never removed. |
| Accelerated paid/Recover rate admission | `demo_recovery.py:_rate_admission`; `recovery_study.py` transfer verifier | A hardcoded human shaping margin is also an implementation of the soft row. Omit it only for independently modeled inactivity; keep raw human guards and actual financial/physical continuation requirements. Zero force arrays alone cannot establish inactivity. |
| Eq. (18) activation | `dual_supervisor.py:initialize/fast_tick`; `recovery_supervisor.py:begin_recover/complete_recover` | After actual settlement, latest packet and raw E/H guards, initialize both coefficients on real QP activation. No QP or activation on guard ticks. Otherwise advance at most once per fast tick. Preserve limiter through QP-active modes and Recover→Track. |
| Offline forecasts and mutable state copies | `demo_supervision.py:clone_supervisor/preflight_block`; `continuous_demo.py:shape_schedule`; `demo_recovery.py`; `recovery_study.py` | Carry actual activation/suspension state through clones, queue forecasts and sampled reference admission, with distinct entry/normal-limiter logs. A newly received packet alone is not activation. |
| Historical matrix diagnostics | `stage5_feasibility.py:replay_saved_qp`; capture callbacks in `stage5_reconstruct.py` and `stage6_late_probe.py`; `stage5_applied.py` | Honor a saved enabled mask when present. Old archives lacking activity metadata retain their explicitly encoded rows; never infer inactivity from zero A/power. New captures must retain the mask. Historical Stage 5/6 results remain historical. |
| Historical anchored shaping schedules | `stage5_reconstruct.py:known_theta_schedule`; copied Stage 6 late probe | These are already-QP-active forensic windows, not a fresh entry implementation. Source/provenance must remain explicit if used with old accepted states. |

The live fixes/tests and full Stage 7 verification have separate fresh outputs;
this frozen before record is never retroactively relabeled conformant. Matching
after probes and production focused tests must be recorded separately.

## Other crosswalk findings and deferred boundaries

The Stage 6 crosswalk's archived numerical nonconvergence is already repaired
by its exact torque-only lexicographic recovery; the genuine BH=0 constant
first-prefix conflict remains a true hard failure. This stage must retain that
separation and the normal rejected/timeout continuation semantics.

No additional manuscript mismatch requiring a new controller policy was found
in the selected finite default instance beyond these two targeted changes.
The following are **not** silently converted into proved equations:

* `dual_ledger.py:robot_storage`, `DualLedgerObserver`: native task storage,
  dissipation and impact separation remain unverified; zero lower credits are
  approved. Recorded robot/ledger residuals are not a complete contact-storage
  or continuous V certificate.
* `recovery_certificate.py:remaining_reserves` and the demo's `ReserveMessage`:
  switching reserves cover the actual pending-prefix/Brake/attached-Yield
  continuation. A separate immediate-Brake-only scalar and a uniform successor
  neighborhood are not established everywhere. Retain the queue/delay naming.
* `dual_supervisor.py:SupervisorConfig`, `demo_supervision.py`: eta constants
  and deterministic simulated latency are empirical inputs. Uniform asynchronous,
  uncertainty and intersample derivations remain deferred by agreement.
* `compliant_yield.py:requested_yield_torque`, common rollout and the shared
  terminal override are one fixed finite-tested policy. Movability plus pH<=0
  is not guaranteed for unrestricted instantaneous human-force directions,
  indefinite horizons, hardware or arbitrary contact evolution.
* Full requested actuator queues are bound in executable certificates but were
  not separately journaled in the historical Stage 6 final receipt. Actual
  commands/pending indicators and finite proof records remain; do not invent
  missing archive fields.

These scope boundaries are reported/deferred, not changed to make the new main
run pass. Accepted Stage 5/6 artifacts, default scenario, limits, capacities,
model bias, force timing parameters, margins and terminal policy stay intact.

## Independent after check: inactive-port target

`results/stage7_conformance_20261118/port_after_independent/summary.json`
records **6/6 matching local-row/QP probes passing** on the live Stage 7
implementation. Each absent/empty-composite/future-direct case now reports
**sigma_H exactly 0.0**, including BH below shaped thetaH and zero velocity.
Active zero-power/nonzero-force contact and inclusive zero-force onset still
retain their rows. No physical state is advanced. The driver forwards the
explicit `soft_enabled` metadata to the solver and records the executed source
hashes; it does not infer a mask from zero row/force/power.

```sh
/Users/carl/code/contactPassivity/.venv/bin/python results/stage7_conformance_20261118/port_after_independent/reproduce_port_after.py
```

This is a narrow algebraic/branch conformance result, not admission of a full
robot trajectory. The frozen before source/output remains unchanged.

## Independent after check: both targets closed in the narrow probes

`results/stage7_conformance_20261118/contracts_after_independent/summary.json`
now records **11/11 matching probes passing**. The corresponding frozen baseline
had **five failures and six passing pre-existing contracts**. Joined, exact
before/after values are in
`results/stage7_conformance_20261118/before_after_comparison.json`.

```sh
/Users/carl/code/contactPassivity/.venv/bin/python results/stage7_conformance_20261118/contracts_after_independent/reproduce_after.py
```

On initial first QP activation and Yield→Recover activation, both shaped
thresholds now equal `[0.101,0.00101] J`, the current raw pair. A new packet
within an active QP still gives only the configured `[0.0005,0.0001] J` normal
limiter increment. Recover→Track retains state. The new raw E/H jump continues
to preempt QP with E priority. All three definitively inactive channel cases
now give sigma_H **exactly zero**, while the active zero-power and zero-force
onset checks remain passing. Neither probe advances physical dynamics.

The after receipt names the starting accepted baseline for comparison and
records the ten executed live source-file SHA256 values; Stage 7 was not yet
committed when these probes executed. The before package/source remains frozen.
These results close the two narrow contract discrepancies; they do not replace
full scenario, continuation, compliance, ledger or playback validation.
