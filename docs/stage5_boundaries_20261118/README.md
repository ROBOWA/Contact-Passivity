# Stage 5 — independent finite KUKA boundary study

Worktree: `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
Branch: `research/kuka-dual-ledger-stage1-20261118`.
Accepted controller/demo base: `e2cce534871ed9eff351373757255886e32cd224`.
All accepted tracked files and the accepted uninterrupted demo are preserved.
New Stage 5 adapters, diagnostics, tests and evidence metadata are committed
separately. Nothing was pushed; no hardware was used.

## What passed, and what did not

* The unchanged canonical main run completed **53.791 s**. All **50 physical
  arrays are byte-identical** to the accepted run, including accounts and
  actuator/human work. The default config and executed runner AST match.
  Wall time was **969.705 s**, an offline measurement, not a deadline claim.
* **62 screening rows:** 56 nominal open prefixes completed; six encountered
  actual first native violations. Separately, 40 hypothetical common backups
  were feasible and 22 were not. A backup inspected at a later screening state
  is **not** proof of initial or closed-loop admission.
* **24 independently initialized applied supervisor rows:** 20 finite runs
  completed with valid applied prefixes; four halted **before any applied
  step**, because no verified fixed-Yield continuation was available. The
  input cannot be rejected on a real robot. These are restricted-policy
  failures, not physical impossibility results.
* Four exact-main-parameter recovery boundary components pass. The ordinary
  full Recover/rejoin is also reproduced in the canonical continuous run;
  the separate Stage 4A canonical runner reproduces all four legacy recovery
  cases using its explicitly different financial configuration.
* `results/stage5_boundaries_20261118/audit.json` checks sampled floors,
  native parity, independent point power, closure, failure classification,
  recovery and unchanged-main consistency. Initial-halt physical metrics are
  normalized to N/A there, rather than presenting empty-array zeros as evidence.

Representative applied rows (all direct forces, not spring-damper hands):

| Case | Declared input | Applied result |
|---|---|---|
| nominal_tool | zero force, TCP | Track, zero correction |
| weak_opposing_forearm | world +Y, 0.02 N | Track, zero correction |
| same_world_tool | world +Y, 0.2 N | Track; 32 ticks above 0.01 Nm correction; peak 0.19725 Nm |
| medium_opposing_forearm | world +Y, 0.2 N | 97 corrected ticks, peak 0.36151 Nm; candidate successor stop fails, so valid current Brake/Yield is dispatched |
| same_world_intermediate | world +Y, 0.2 N | Initial admission halt: predicted Yield outgoing power 17.137 microW exceeds 0.1 microW tolerance |
| assist_forearm | world -Y, 0.2 N | Initial admission halt: later Yield outgoing power 10.152 microW; initial assistance does not guarantee Yield power sign |
| strong_opposing_forearm | world +Y, 2 N | Prospective QP numerical failure; valid stored Brake/Yield, actual 2 N input; 1.25648 mm added vector deflection vs same-entry no-force counterfactual |
| calibration_mismatch | 0.2 N; predictor scale 1.10, force calibration 0.95 | Track; 121 corrected ticks, peak 0.32069 Nm; max debit prediction error 1.679 microJ |
| both_below | both raw guards near; no force | E guard wins, permanent TerminalYield, both actual floors positive |
| stale_packets | 60 ms delivery | Reserve expires at 12.051 s; verified Brake/Yield; no stale scalar used to admit new QP |
| halfturn_forearm_minusY | world -Y, 0.2 N, actual 15 s source | 67 corrected ticks, finite Track pass |
| halfturn_tool_plusY | world +Y, 0.02 N, actual 15 s source | Initial Yield check fails at 0.117794 microW; tolerance remains 0.1 microW |

All 24 rows, including the other intermediate-link passing directions, exact
transverse case, near-above/below margins, fault injections and faster packets,
are in the committed `evidence/audit.json`. Full row definitions, solver
statuses/active rows/slacks, pending/applied commands, raw/shaped thresholds,
event times, measured timing, phase, actual work and physical extrema remain in
`results/stage5_boundaries_20261118/{applied,applied_supplemental}/CASE/`.
`config.json`, `initial.npz`, `ticks.json`, `events.json`, `physical_log.npz`
and `summary.json` identify each starting state and its finite scope.

## Screening grid and first failures

Two actual circular phases (12 and 15 s), three material points, fixed world
+Y/-Y/+X, and 0.02/0.2/2 N produce 54 rows. Six forearm body-frame rows test
rotating direction and `fdot`; two tool -Z ramps request 100/500 N. The full
ramp/plateau/release is 50/100/50 ms. Tool TCP is `sphere_tool:(0,0,.137)`;
forearm is `link5:(0,.04,.12)`; intermediate is `link3:(0,.045,.2155)`, in m.
Their different generalized maps are recorded, not approximated by one EE map.

The 100/500 N requested ramps halt after **11.75/6.50 ms**. Actual force reached
only **8.356/8.026 N**, while table force first exceeds the 15 N ceiling at
**15.246/15.389 N**. The runner does not sustain the requested peaks or continue
past the first violation. Four other open rows first cross the human floor.
Hypothetical backup failures comprise 18 positive-Yield-power, two physical and
two human-floor failures. Exact traces and causal first rows are preserved.
No uniform grid interpolation or full force envelope theorem is claimed.

Independent native point power vs generalized applied-force work agrees within
**2.78e-17 W**; independent settlement replay error is exactly zero, global
screen ledger closure at most **1.51e-14 J**. Applied passing prefixes are
bit-identical to their original-model admissions with zero debit discrepancy.
The deliberately mismatched QP predictor is a separate sampled-state model.
For seven cases that actually execute the entire initial admitted common
suffix, independently measured paired max-prefix reserves match prediction
exactly or within 1.07e-14 J. Other actual Track paths do not realize that
hypothetical initial Brake route: their reserve comparison is N/A, not zero.
The 62-row screen took 44.598 s using two workers; summed measured run-case
wall times of the 24 applied rows are 232.033 s. These are offline costs.
Maximum torque-slew utilization can reach one; floating roundoff is handled by
named existing tolerances, not by relaxing limits.

## Recovery boundary scope

`results/stage5_boundaries_20261118/main_config_recovery_final/`:

* **Adequate funding:** actual 28.15 s ordinary-Yield state, full future
  refill/Recover/termination admission, one physical **30 microJ** paid jump,
  exact E/H jump closure, 2 ms actually applied. This is not a second fully
  applied rejoin. The full main/canonical rejoin is separate evidence.
* **Insufficient:** same q/v/controller/H, explicit component-only initial
  available E **0.12417974648 J**, 1 microJ below the chosen full-plan bound
  **0.12418074648 J**. No payment, identical fixed piY, TerminalYield latched;
  2.5 s, minimum E/H **0.12417472548/0.002555696887 J**, positive Yield work zero.
  It does not prove every other recovery policy is unaffordable.
* **Dwell recontact:** actual Yield seed, independently active window at
  27.950 s resets dwell even at zero force onset; ready again at 28.400 s.
  No payments. This component remains in already verified Yield and tests
  contact/dwell/payment denial, **not** a fresh recontact Brake transition.
* **Connector recontact:** actual 30.0 s Recover/Connector q/v, controller,
  banks and 31 ms pending accepted commands. Fresh changed-input route includes
  that pending prefix, held delay, common Brake and 2.5 s piY. Actual finite
  replay **2.612 s**, minimum E/H **2.038836157/0.005472882802 J**, max positive
  Yield power/work zero. No transfers.

These independent branches freshly bootstrap supervisor packets/shaping clocks
and continuation admission from audited physical/controller/account states;
they do not restore the original manager's entire packet queue. Connector
recontact uses a newly computed current-input certificate, with a distinct
same-time handle after initialization, never the old conditional connector.
Development output folders `main_config_recovery*` other than `_final` and
`connector_debug*`/`connector_v5` are retained diagnostic attempts, excluded
from the accepted boundary grid. Early assertions were fixture initialization
bugs, not attributed to the controller or hidden by overwriting their files.

## Three separate failure classes

1. The main run's actual source is **63.210 s**. Its unapplied prospective
   sample **63.212 s** fails level 2 at both **30k/300k iterations**, with
   required normalized soft slack **0.2634094279**. Reconstructed original
   hard rows are feasible, Phase-I zero. Verified Brake starts first;
   the E raw guard at **63.221 s** latches during Brake. This is not a
   fault-free E-guard-first braking event.
2. Genuine **BH=0** first-prefix row: **1.257265 microJ** outgoing debit,
   first torque gradient exactly zero, `account_prefix` alone infeasible;
   actuator/slew subset feasible. A restricted affine/policy boundary, not
   universal physical impossibility.
3. Explicit tight **9 N verifier** and virtual timeout/artificial hard row
   are fault injections. They are separately named, not disguised as natural
   QP infeasibility. Rejected candidates are never applied; valid current
   continuations are independently replayed in the original configured domain.

`failure_categories.json`, `late_level2_reconstruction/`, and per-case
`QP_analysis/` retain complete saved numerical problems and group feasibility.
Phase-I relaxation and removed-group reruns are analysis only, never commands.
The late future matrices were not originally archived: causal reconstruction
matches all past q/v bitwise and saved requests within 5.09e-11 Nm, and exactly
matches theta/intercepts, but cannot be byte-compared to unsaved original A/H.

## Reproduction

Run from the worktree; `PY=/Users/carl/code/contactPassivity/.venv/bin/python`.
Use new output paths; runners deliberately refuse to overwrite prior results.

```sh
$PY -m kuka_table_sim.stage5_screen --out results/NEW_screen --workers 2 --source-cache results/stage5-direct-screen-probe-20261118/sources
$PY -m kuka_table_sim.stage5_applied --help
$PY -m kuka_table_sim.stage5_applied --out results/NEW_applied
$PY -m kuka_table_sim.stage5_supplemental --out results/NEW_supplemental
$PY -m kuka_table_sim.stage5_snapshot_replay --source results/stage4b-continuous-attempt6-20261118 --out results/NEW_seeds
$PY -m kuka_table_sim.stage5_recovery_boundary --out results/NEW_recovery_boundary
$PY -m kuka_table_sim.stage5_audit --out results/stage5_boundaries_20261118/audit_recheck.json
$PY -m pytest -q
```

The recovery runner's declared `SEEDS` constant selects the preserved audited
Stage5 seeds; regenerating them to `NEW_seeds` is a separate provenance check.
See `late_level2_reconstruction/README.md` for the exact forensic command and
`visual_notes.md` for log-driven plot/playback provenance. Canonical commands:

```sh
$PY -m kuka_table_sim.dual_ledger_study study --out results/NEW_ledgers
$PY -m kuka_table_sim.circular_study --out results/NEW_circle
$PY -m kuka_table_sim.dual_candidate_study --out results/NEW_candidates
$PY -m kuka_table_sim.stage3_supervised_study --case all --out results/NEW_stage3
$PY -m kuka_table_sim.recovery_study --case all --out results/NEW_stage4a --seed results/stage4a-recovery-probe2-20261118/seed
$PY -m kuka_table_sim.continuous_demo --out results/NEW_main
```

Raw startup energy rises in the nominal probes are preserved. Reported steady
cycle slopes use the recorded post-entry/cycle windows, not the whole-run net
change; there is no mid-run account reset.

The nominal ledger/circle, candidate, Stage3, legacy recovery and unchanged-main
reproductions are stored as `results/stage5_boundaries_20261118/canonical_*`.
The canonical BH0 case intentionally fails its first native prefix; it is not
counted as a successful safety scenario. See committed validation metadata for
final commands, pass counts and source hashes.

## Limits and source gap

`equation_map.md` audits the supplied normative equations against actual code.
The exact nine-page PDF is unavailable locally; no invented PDF quotations or
complete source-text verification is claimed. Known material-point force is an
independent simulation input, not an estimator. Direct-wrench HOCBF uses
`dpH=-fdot^T vc-f^T ac`, including rotating body-frame direction; it does not
reuse the spring-damper D term. Native-contact derivatives differ from the
local model; the original simulation verifier admits actual finite steps.

Native MuJoCo contact storage/dissipation is not separately certified. Physical
credits remain zero; no task/model residual, elastic refund or floor reset is
introduced. This audit establishes ledger and finite-sampled implementation
evidence, not a complete continuous passivity/contact certificate. Outside the
tested input/known-future family, verification may fail. Higher forces can hit
geometry before guard action or make the fixed Yield family violate outgoing
power: the correct result is an explicit fixture halt, not a claim of operator
safety, physical force rejection, arbitrary-user feasibility or hardware
readiness. No uniform invariance/recursive feasibility, realtime deadline,
indefinite terminal behavior or asynchronous bound is proved.

Larger-than-tested input does not imply merely needing a larger tank: the
large -Z ramps violate the 15 N physical ceiling while positive balances
remain, and even 0.02 N at a different site/phase can miss the fixed-Yield
power tolerance. Increasing financial margins cannot repair those physical
or power-sign failures. Wider input/recovery coverage would require separate
policy, contact and solver validation; no such behavior is changed here.

The committed CSV copy uses LF line endings; the original CSV bytes and hash
remain preserved in the result directory and artifact inventory.

Final validation: **469 full tests passed in 338.99 s**, **31 Stage5 focused
tests in 25.65 s**, **168 artifact checks**; video **52/52 frames** decoded.
Exact commands/log receipts: `evidence/validation.json`. The committed source
manifest identifies all 17 frozen new executable/test files.

Validated executable/source revision: `08cc667ed44f3294ebe8580dc82430374abe16d8`. All 90 independent
case-index rows name this revision; it contains exactly the frozen executed
source hashes. This provenance annotation is a later metadata-only commit.
