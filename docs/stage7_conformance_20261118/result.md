# Stage 7 result — conformance verified, full scenario not accepted

**The two requested conformance fixes are implemented and tested. The unchanged
continuous scenario does not complete. Stage 7 is not an accepted replacement
for the preserved Stage 6 full demonstration.**

Starting HEAD: `55de11b84fa8f727423e2bdb853dfa7142da9aa7`; continuing branch
`research/kuka-dual-ledger-stage1-20261118`. Final local revision is recorded in
`results/stage7_conformance_20261118/validated_commit.json` and the handoff.
No scenario/physical/numeric constraints, gains, margins, input parameters,
budgets, phase settings, fixed piY, or committed-command delay were retuned.

## What is verified

* Frozen Stage 6: five expected conformance failures, six existing contracts
  pass. Matching Stage 7 probes: **11/11 pass**, without physical integration.
* Inactive human variables are omitted and reported sigmaH is **exactly zero**,
  even below shaped thetaH. Current structured model/activity establishes
  inactivity; zero power/force never does. Active zero-power, zero-amplitude,
  onset/re-entry and unknown/stale activity retain the appropriate row.
* Actual human debit prefixes, hard zero floors and original-plant joint
  successor verification remain. New archives save Boolean applicability;
  historical matrices without it retain original interpretation.
* QP entry initializes both thresholds to latest raw values after guards;
  active ticks limit once. New packets do not reset the filter. Component
  tests verify suspended Recover entry and active Recover→Track retention.
* The observed prefix has **one actual activation**, **13,812 normal limiter
  updates**, **12,400 inactive QP model records**, and **no observed formula
  violations**. Actual Recover→Track coverage is absent, not claimed passed.
* **513 full regressions passed in 357.23 s**. Broad focused checks: **164
  passed**. The obsolete test that demanded a QP correction from an inactive
  human intercept now uses the always-applicable controller row; a separate
  regression checks the inactive stale-H case succeeds without shortening.

See `baseline_and_crosswalk.md`, `inactive_contract.md`, and
`shaping_contract.md` for source locations, tests and deferred theory scope.

## First attempt and in-scope ordering repair

`continuous_default/` remains a failed first attempt. Its uncommitted planner
formed a QP at 25.814 s even though a known queued packet required H guard at
25.813 s. Causal reconstruction matches 55,240 past native states bitwise with
zero request error. Raw H=.001494167426 J exceeds predicted BH=.001365915850 J.
The later QP's genuine zero-gradient 6 N Track force-floor conflict is therefore
not a reason to reject the earlier valid prefix before its already due guard.

The corrected planner stops the **uncommitted** proposal before that guard,
certifies its three identical valid commands and joint tail, and leaves the
next actual tick to receive/test/dispatch the guard. No existing queue, held
step, threshold or force bound is changed. The joint-tail probe is feasible,
with minimum banks 1.845293/.000946825 J. See `first_failure_diagnostic.md`.

## Original-initial-state rerun

`results/stage7_conformance_20261118/continuous_guard_ordered/`:

| Actual evidence | Result |
|---|---|
| Config and initial arrays | Exactly equal to accepted Stage 6 |
| Recorded actual interval | **12.000–28.213 s**, 16.213 s uninterrupted verified prefix |
| Initial wipes / weak input | 2.00045 actual turns; weak correction zero; Track |
| Medium input | 517 corrected ticks, peak .374099 Nm; Track |
| Strong input | Visible correction, then **real raw H guard at 25.813 s** |
| Ordinary Yield | Strict entry **25.894 s**, same fixed piY |
| Actual minimum banks | bE **1.327470416 J**, BH **.000946824911 J**; both zero floors valid |
| Actual ledger closure | Maximum **4.04122e-14 J** |
| Ordinary Yield power/work | Maximum positive pH **3.89121e-10 W**, positive work **2.45856e-12 J**; unchanged 1e-7 W tolerance |
| Same-entry response | **1.229253 mm** vector difference vs no-secondary input over actual 2.319 s; exceeds unchanged 1 mm criterion |
| Rejected-QP fallback after repair | None; one administrative stop before known raw guard |
| Paid transfer / Recover / later E-first / TerminalYield | **Not reached; not claimed accepted** |

The prefix remains within its admitted physical/ledger domain. It stops because
an entire recovery plan cannot be admitted, before payment or recovery motion.
The 42-gate reader correctly reports overall **false**, including unobserved
rejoin/terminal coverage; it does not turn missing phases into vacuous passes.

## Remaining physical blocker, reproduced independently

At actual source **28.213 s in Yield**, recovery proposes a waiting/approach
trajectory. Its **unissued** NormalApproach fast step at **29.411 s** is rejected:

* Original-plant normal force: **35.3246083347 N**; biased predictor:
  **33.6504710617 N**; unchanged hard upper bound: **15 N**.
* Limiting native row: `force_upper_N:3`, raw excess **20.3246083347 N**,
  tolerance **1e-7 N**. Endpoint rows independently show the same contact event.
* Pre-step sphere/plane gap **42.7311 micrometres**. Actual normal velocity
  **−69.2220 mm/s**, reference **−1.35782 mm/s**. Requested-to-slew-processed
  torque difference **29.3492 Nm**. Both banks are positive, human force zero.
* Fresh contact-free dwell **.363 s**, above .3 s. No QP or paid-transfer call
  occurs before this private-prefix rejection. Reference entry x/v/a errors
  are **exactly zero**, ruling out an entry-jet/clock mismatch.
* Independent replay of 64,852 past native steps matches q/v bitwise and
  nominal requests exactly. Failed snapshot SHA256 matches
  `23caf3769067840a1e50e871d06a7dc57a3a2995eb8c51d2656914dee9112c54`;
  failure time and all force samples match the main proposal exactly.

This is tracking/contact fragility of the selected unchanged NormalApproach
under actual actuator slew from the new Yield state. It is not either targeted
conformance gap, numerical QP nonconvergence, a human-budget floor failure or
insufficient paid-refill funding. A different verified approach/governance or
recovery-planning choice is needed to pursue the full run; that larger choice
is deferred rather than retuning limits/reference/controller to obtain a pass.
This is not proof that no physical recovery policy exists.

Exact snapshots, native traces, controller memory and commands:
`results/stage7_conformance_20261118/recovery_failure_diagnostic_verified/`;
see `recovery_failure_diagnostic.md` for the standalone command.

## Comparison and local artifacts

All 50 native arrays match Stage 6 before **24.830 s** (51,320 samples).
First applied-torque/physical divergence is 24.830 s, during the medium episode;
first rendered threshold-overlay difference is **12.000 s**, the required raw
entry initialization. The tighter human shaping changes intervention and the
later Yield state. The script/config/initial state remain fixed; force traces
are not a matched open-loop ablation because anchor construction is state-based.

* `visuals/prefix_diagnostics/diagnostics.png`: actual prefix only, explicitly
  labeled saved prefix / full continuous pass not established.
* `visuals/rejected_recovery_force.png`: separately labeled **unissued** replay;
  the 35 N force was not applied in the actual run.
* `visuals/verified_prefix_not_complete.mp4`: new actual-data native playback,
  **1280x720, 20 fps, 325/325 frames decoded**, 16.25 encoded seconds covering
  16.213 actual seconds with exact timestamps. **Not a complete demo.**
  Size **2,350,650 bytes**; SHA256
  `42a9a31efb4bb21b8d6f203b24688e9cec4ccc306b503ca80d20c1901e66535c`.
* Stage 6's accepted 1,077-frame full video and all Stage 5/6 artifacts remain
  preserved; this prefix does not supersede them.

All paths above are under `results/stage7_conformance_20261118/`. The inventory
records exact paths, bytes, hashes, sources and validation receipts. The inherited
plotter name “Stage 4B” denotes the rendering pipeline, not reuse of old data.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.continuous_demo --out results/NEW_stage7_original_default
$PY -m kuka_table_sim.stage7_evidence --run results/stage7_conformance_20261118/continuous_guard_ordered --out /tmp/NEW_stage7_evidence.json
$PY -m kuka_table_sim.stage7_recovery_probe --source results/stage7_conformance_20261118/continuous_guard_ordered --out results/NEW_recovery_diagnostic
$PY -m pytest -q
```

The unchanged-scenario command currently exits with failed recovery admission;
that is the reproducible result. No uniform/theoretical, realtime, arbitrary-user,
hardware-safety or indefinite terminal claim follows. Native contact-storage
certification and async constant derivation remain deferred. No push, hardware
execution, publication or service/configuration change occurred.
