# KUKA A/B/C audit — final closure

This is the final handoff after checkpoint2 at50948651. Previous reports,
accepted Stage5–13 artifacts, frozen failures, and unrelated root edits remain
unchanged. This report and FINAL_METRICS.json supersede checkpoint2's pending
items. All requested bounded closure runs finished; no controller redesign,
physical-limit/tolerance relaxation, hardware execution or push occurred.

Mac worktree:
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
New evidence root:`results/kuka_compute_audit_20261119/closure/`.
Prior controlled B pairs and broader C profile remain in`checkpoint2/`.

## Current entry points / 默认设置已明确

Both Stage12 PlanarConfig and Stage13 GridConfig now default to
`Track_force_low_N=None` and`tool_speed_m_s=None`. A small centralized
`current_experiment_policy.py`supplies matching CLI selections. Normal usage:

```sh
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage12_study --out results/NEW_stage12_current
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage13_study --case S4_D1 --out results/NEW_stage13_current
```

Use`--tcp-speed-policy old-enabled`to reproduce the historical0.2m/s acceptance
policy; independently add`--keep-track-floor`only when a6N historical comparison
requires it. Stage13`--out`overrides the output path without changing the
read-only plan or accepted artifacts. Generic legacy DemoConfig remains6N/.2.
Config and actual CLI are saved. Full examples are in CURRENT_ENTRYPOINTS.md.

Only the approved supplementary rows are omitted. The10N reference,15N ceiling,
joint/workspace, physical zero account floors, torque amplitude/slew,
joint2rad/s, terminal handoff.03rad/s, verified continuation and raw guard
ordering remain. TCP speed telemetry and policy-bound certificate/cache
identities remain. SEARCH/contact/capture readiness is separate and unchanged.

## A. Three current FROM-ADMISSION reproductions

Each test loads its exact archived compiled plant, native/controller state,
previous torque and reference phase, then admits the same3J availableE/8mJH,
with8J/8mJ capacities. The original direct-force chronology and all other
settings remain; both supplementary limits are disabled. These are explicitly
**legacy actuator-work accounting fixtures**, not the full Stage13
gravity-settled application. No balance is reassigned after physical execution.

| Exact historical case | Actual rejection/root → failed future [s] | Actual Track | Result |
|---|---:|---:|---|
|same_world_tool_tcp_plusY_2N|23.200→23.209|20ms|hard LP empty; verified fallback|
|same_world_intermediate_plusY_2N|23.380→23.385|200ms|hard LP empty; verified fallback|
|actual_tangent_plus_2N|23.380→23.384|200ms|hard LP empty; verified fallback|

All actual root q/qdot and previous commands match historical sources exactly.
Tool/middle FIRST state and previous torque are byte-exact. Tangent reaches
the same clock and rejection: q-position differs at most3.84e−14rad,
q-velocity3.41e−11rad/s and previous torque2.19e−11Nm; full integration-state
max1.706e−8 is acceleration warm-start state. Its forecast is numerically
equivalent at that scale, **not byte-identical**. No changed historical root,
force timing or state reset was used to avoid failure.

The confirmed joint7/slew mechanism remains. Prior HOCBF-optimal negative wrist
torque in the discarded queue drives a low-inertia wrist toward−2rad/s. At the
failed node, nominal wants reversal but is already at the upper physical slew
endpoint. The single last-prefix joint7 speed row plus torque/slew box is
inconsistent; amplitude is far from saturation. Direct human generalized
wrist torque is approximatelyzero. Deleted force-floor/TCP-speed rows do not
repair that retained conflict. Earlier counterfactuals, native predictions,
force maps and matched successful radial case remain in checkpoint2.

这些失败状态属于未提交预测分支。实际执行的是更早启动的已验证 fallback；
不能把同一数字时刻的实际低速与被拒分支的高速拼接成一次突跳。
Current branch captures save root controller/native state, every preceding
uncommitted torque/state, failed snapshot/matrix, and actual mode/event tape.

None of the three completes its declared240ms Track window. All provide
verified finite protection and sampled Brake/Yield/release evidence. Actual
minimumE/H are2.963087J/7.332900mJ(tool),2.929241J/8mJ(middle),
2.945269J/8mJ(+T). Actual maximumFn is10.005101/11.005269/10.785639N and
joint speed.732239/.493200/.656579rad/s. All retained physical/account checks
pass. A result`verified_protection=true`is not task completion.

Raw closure paths:`runs/A_tool_profile2`, `runs/A_middle_profile2`,
`runs/A_tangent`. Early`A_tool`/`A_middle`physics runs remain, but their outer
candidate timing alias was obscured by the capture wrapper; final C excludes
them in favor of profile2. No rejected attempt was deleted.

## Natural native rejection / 真实模型验收拒绝

`opposing_forearm_2N`was also rerun from its archived admission under the same
current policy. No fault injection was needed. Actualroot23.200s rejects a
solved candidate at speculative23.208s. FIRST state and previous torque match
the historical record exactly.

At the last native endpoint:

| Prediction at identical state/candidate | Fn [N] |
|---|---:|
|Affine QP row|14.988492451|
|Nonlinear calibrated predictor|14.988540462|
|Independent original native model|15.248319408|

The approximate model uses solref.021s versus native.020s. At this held
candidate, native−approximate=.259778946N while nonlinear−affine=.000048011N.
This case is dominated by the declared contact-model discrepancy, not the
local affine approximation error. The original15N rule correctly rejects
`force_endpoint_upper_N:3`; raw native step forces also exceed15N. Rebuilt
matrix and native diagnostic trace match saved values exactly.

The candidate is never dispatched. Actual Track is20ms then verified fallback;
actualFn≤10.005101N, minE2.963740J/minH7.699118mJ. This is solved-but-native-
rejected, distinct from an empty hard QP or a numerical solver failure. Data:
`runs/native_rejection/`and`review/native_candidate_four_substeps/`.

## B. Gate-off results retained accurately

The controlled2× pair still tracks100ms then executes identical verified
fallback. Old-enabled rejects its hypothetical Brake first at16.3145s,
TCP.201407221m/s. Disabled advances that **hypothetical** prefix2.25ms further,
then rejects joint5 qdot=−2.004152565rad/s at16.31675s, TCP.214948823m/s.
The finite saved rejected-prefix peak is.216083775m/s(.205341785old), not
a peak of a completed2.5s tail. Failed returned certificates contain only
truncated queued prefixes; full rejected-tail captures are separate.

No extra2×Track command is admitted; actual TCPpeak remains.083636410m/s.
Both policies'53actual native arrays are byte-identical.1.5×both completes
600msTrack including380ms after release, peak.038919405m/s, forceRMS.067610N,
minE2.865968J/minH7.145405mJ; arrays again byte-identical. The1.5×source was
independently physically reached at its own speed, not changed at a failed2×state.
Task completion and verified fallback remain separate fields in all final data.

### Release versus paid Recover

The direct-wrench pairs observe release and quiet Brake/Yield settling(2×)
or continued post-release Track(1.5×). They do **not** implement paid Recover.
The accepted Stage13 timing component also ends inBrake; no full executed
Yield/Recover claim is added.

The existing integrated owner is not a drop-in continuation for these sources:
`demo_runtime._hand_spec`rejects DirectSmoothWrench; recovery paths require
structured`base.episodes`; Stage9 initializesTrack and exposes no complete
direct-source initialized-Yield owner. The saved direct`yield_entry.npz`lacks
the full controller/paid-contact history required by that owner. The older
recovery fixture additionally hardcodes.04J/s andetaH.00005J, rather than the
matched.003J/s and.00115J; running it would break the comparison.

The rejection contract was checked without stepping a simulator. A zero-future-
force representation after actual release/dwell might be physically equivalent,
but requires a new audited full-state/port/history handoff, fresh post-payment
continuation and connector admission. No existing supported runner/config
provides all of that unchanged. Therefore same-source paid refill/connector/
rejoin is explicitly **unverified**, not declared physically impossible or
silently replaced by a different recovery fixture. See architecture/NOTES.md.

## C. Failure pipeline timing and solver lifecycle

Heavy timed jobs were serial. A single failed-decision observation per natural
fixture was measured with ns monotonic wall/CPU timers and nested spans.
The explicit watchdog below is separate. Diagnostic matrix rebuilding/Phase-I
and I/O after rejection are recorded separately from candidate work.

| Path(n=1each) | Candidate [ms] | FD [ms] | Level1 HiGHS [ms] | OSQP solves [ms] | True native [ms] |
|---|---:|---:|---:|---:|---:|
|Tool hard-empty|12.496917|10.470792|.793875|0|0|
|Middle hard-empty|12.425500|10.451333|.724833|0|0|
|+T hard-empty|13.161958|10.998459|.838459|0|0|
|Natural native rejection|530.046208|10.902167|2.655250|511.951792|.817541|
|Injected virtual watchdog|1.068750|0|0|0|0|

For the three empty hard LPs, Level1 status2 terminates normally: Level2 and
native-candidate validation are genuinely not called, rather than missing
timing. Natural native rejection includes two numerical OSQP attempts and
the existing certified torque-only recovery; three successful Level1 calls
total2.655ms. It is a rare combined numerical-retry/native-rejection observation,
not a typical530ms solve or a statistical failure frequency.

The existing explicit`qp_timeout`virtual fault was separately replayed from the
1.5×source. It triggers on a cheap nominal optimum before native validation,
then uses the verified cached fallback. It changes no real hard limit and is
not a measured-wall deadline monitor, natural timeout or unsafe execution.
Data:`runs/watchdog/`; taskTrack0ms, protectionverified, minE2.963914J/minH7.918939mJ.

Switching to the valid fallback costs.040–.057ms in these observations. The
complete corresponding admission-to-first-fallback-block costs are970.222,
2371.827,457.152,2395.245,2249.694ms respectively. They include the lookahead
queue attempt, verification/cold admission and optional diagnostic evidence
generation, not just the last candidate. Post-rejection diagnostic FD costs
about10.2–11.1ms and diagnostic LP5.3–6.6ms, explicitly separated. Native block
commit time is stored independently. Never sum nested inclusive component
times or interpret paused virtual time as hardware deadline misses.

The previous2354-decision nominal/active/near-H-guard/retry/successor-rejection
profile remains valid and unchanged. These five closure paths complete its
missing hard-empty/native-rejection/explicit watchdog coverage. Small n is
reported directly; rare-path p95/p99 are not reliable tail estimates.

### Objects are rebuilt, not warm-start reused

Every SciPy`linprog(method='highs')`creates a fresh `_Highs()`and passes/runs a
new model(installed`_highs_wrapper.py:135,193,206`); no retained basis is used.
Each augmented Level2 attempt creates`osqp.OSQP()`and callssetup
(`dual_candidate_qp.py:233–240`)with **warm_starting=False**. Retries rebuild
again. The torque-only recovery seeds SLSQP from the current Level1 witness,
not a previous tick. Global library/threadpool persistence is different from
optimization-state reuse. Existing`warm_solver_calls`means only subsequent
calls in the Python/library process; new metadata states that explicitly.
Observed process threads1→5 afterHiGHS remain recorded; envvars1did not force
single-thread execution.

## Conditional timing budget / 有条件的 Amdahl 估计

Measured current active candidate mean17.7585ms and complete solver mean2.0048ms
come from nearby but not identical sample populations. The following is a
conditional component-mean budget, not a per-sample lower bound or WCET proof:

| Assumed solver speedup | Candidate budget [ms] | Conditional total speedup |
|---|---:|---:|
|1× measured|17.7585|1.000×|
|2×|16.7561|1.060×|
|10×|15.9541|1.113×|
|Zero solver cost|15.7536|1.127×|

Zeroing the solver still leaves~15.8ms candidate work, before full admission/
commit. Even zeroing FD and solver optimistically leaves~3.09ms. Full cache
certificate mean/median4.928/5.083s(n35) cannot sit on a kHz synchronous command
critical path.100Hz reserve packets merely extract already-certified remaining
prefix maxima with simulated latency; no asynchronous wall-clock worker rate
or actual hardware deadline-miss statistic was established.

Across the five earlier profiles, solver-labelled EXCLUSIVE work is only
2.8821/358.9168s(.803%); perfect solver elimination bounds workload speedup at
1.0081×. Hypothetical native replay202.987s, backup-own work42.329s and model
setup23.667s dominate. These are measured category costs, not validated gains.

Priorities: exact-state/common-policy duration-prefix reuse, eliminate duplicate
queued-prefix replay, and immutable-model/private-data lifecycle. Persistent
solvers and validated native sensitivities are plausible engineering goals;
actual gains remain unmeasured. Moving proof work off the command path requires
a separate ready-continuation/coverage/age/deadline architecture validation.
No promise of500Hz/1kHz follows from this benchmark or other robots' literature.

## Validation, data and handoff

The913-test checkpoint2 baseline is retained. Final focused checks pass
**60tests in21.87s**, overlapping that suite; no misleading sum is used.
Independent raw-evidence validation passes all four natural runs and watchdog,
including source/account/port consistency, gatesNone, physical ceilings/floors,
torque/slew, sampled Yield power, branch identities and zero profiling errors.

Stable outputs: FINAL_METRICS.json, FINAL_ARTIFACTS.json and CURRENT_ENTRYPOINTS.md
beside this report; raw closure data/failure_timing.csv/failure_validation.png
under the Mac evidence root. Earlier three branch/runtime figures remain at
`checkpoint2/plots_v2/`, with source/hash manifests. No new video was necessary.
Reproduction commands are in FINAL_REPRODUCE.md. All necessary bounded runs
are finished; paidRecover compatibility, continuous/unknown-input guarantees
and engineering optimization are explicit scope limitations, not claimed results.
