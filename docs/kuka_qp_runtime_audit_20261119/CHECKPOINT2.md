# KUKA QP / runtime audit — checkpoint2

Baseline: clean `194dfdc59f9a878607496b91bca95bcbcb7551b6`, branch
`research/kuka-dual-ledger-stage1-20261118`. Simulation only; no push/hardware.
All accepted Stage5–13 artifacts and unrelated root edits remain intact.
This checkpoint implements the authorized supplemental-speed policy change,
corrects branch provenance, runs controlled comparisons, and expands timing.

Evidence root on this Mac:
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/kuka_compute_audit_20261119/checkpoint2/`.
`METRICS.json` is the compact machine-readable report; raw traces remain under
that root. Commands are in REPRODUCE.md; file hashes in ARTIFACTS.json.

## A. Historical hard conflict: confirmed cause, corrected branch

**上一检查点的同一数字时刻比较混合了两个分支。** The rejected FIRST
`state.npz` belongs to a future private proposal, whereas same-time
`physical_log.npz` already belongs to executed cached fallback. There was no
one-step jump from the latter low velocity to the former forecast velocity.
The complete source/controller/command chronology and then discarded prefix
reproduce all three FIRST integration states and previous torques exactly.
See `branch_audit/first_replay_v5/*/{analysis.json,predecessor_history.json,prefixes.npz}`.

| Case / point / world direction | Actual admission / rejected future [s] | Future qdot7 start → native end [rad/s] | Future previous / limited nominal tau7 [Nm] |
|---|---:|---:|---:|
|same_world_tool_tcp_plusY_2N; sphere_tool(0,0,.137), +Y|23.200 /23.209|−1.759687→−2.160462|−.669467 /−.519467|
|same_world_intermediate_plusY_2N; link3(0,.045,.2155), +Y|23.380 /23.385|−1.624950→−2.019646|−.600303 /−.450303|
|actual_tangent_plus_2N; link5(0,.04,.12), fixed +T|23.380 /23.384|−1.807837→−2.215877|−.607211 /−.457211|

All use phase2.925869958rad and a direct known smooth2N profile: onset23.200s,
50ms rise/100ms plateau/50ms release. +T=(-.214053429,-.976821954,0).
These are prescribed simulation inputs, not estimated forces or native human
collision inference. Force at the rejected forecast sample is only.087415N
(tool),.326160N (middle),.381053N (+T);2N is the programmed peak, not the
instantaneous force at failure. The declared source starts are physically
matched, but port and direction, later actual roots and discarded states differ.
Tool/middle source revision is3d38cc1a5dd6f0dda37670fae7e5d0dd59822d67;
tangent usescb08d7c1ea1c9e6926affbaf52988cf546bcd599.

The first conflicting quantity is **joint7 negative velocity**, not a table
collision/workspace/6N-floor boundary. In the tool discarded queue, the active
HOCBF row selects tau7≈−.15,−.30,−.45,−.60,−.66947Nm. Its positive torque7
gradient means negative correction reduces the modeled shaping LHS. By the
failed node the raw nominal asks+.169765Nm, but physical slew permits only
previous+.15Nm=−.519467Nm. A small-inertia wrist (M77=.00131kgm², inverse≈799)
continues accelerating negatively. Tool qdd7 decomposition [rad/s²]: actuator
−420.743, known human−.528, bias−2.665, contact constraint+23.159 →−400.777.
Direct human generalized torque7 is approximately zero. Middle/+T show the
same mechanism, qdd7≈−394.728/−408.075.

Thus small external wrench maps do not imply small internal corrections or
absence of future conflict. This is primarily earlier QP-chosen wrist torque,
its native inertia/coupling, and finite slew reversal. The soft row alone cannot
make a fixed hard polyhedron empty: earlier soft-optimal corrections produce
the speculative state at which the retained hard rows conflict. The entire
unsafe future queue is discarded before execution; cached fallback starts at
the earlier actual admission time. Tool has0actual meaningful correction ticks;
middle/+T each21 in earlier accepted blocks, distinct from discarded forecasts.

### Sufficient conflict and counterfactuals

The single last-prefix `joint_speed_minus:27` row plus actual torque/slew box
is already inconsistent. Exact box minimization gives positive gaps
.153035/.0196086/.211964rad/s (tool/middle/+T), including original tolerance.
This is a sufficient subset, not an IIS or proof of physical impossibility.
Saved matrices/upper bounds reproduce exactly; calibrated/native final qdot7
agree within.000151rad/s. No solver tolerance was changed.

| Analysis-only change at identical FIRST state | Result |
|---|---|
|Remove positive force floor|hard LP remains infeasible|
|Remove supplemental TCP speed row|hard LP remains infeasible|
|Remove torque amplitude bounds only|hard LP remains infeasible|
|Remove joint7 velocity rows|affine feasible, original native rejects joint velocity|
|Remove slew only|affine feasible; original native rejects slew|

No-slew witnesses require extra positive delta_tau7 of.206264/.025235/.276814Nm
while the original feasible delta_tau7 interval is[−.3,0]Nm. +1mNm interior
versions pass native state/account rows but still reject **only torque_slew**.
These torques were diagnostic replays, never operating commands. Candidate
normal forces remain10.412–10.418,7.503–7.545,13.520N, workspace margin≥13.782mm,
and TCP speed≤20.600mm/s. Therefore the old6N row is not the cause here.
Removing both unrelated force/speed rows cannot repair the retained singleton
speed/slew conflict. Full new from-admission repeats of all three A cases are
not claimed; current-code exact-state counterfactual evidence is established.

There is no separate.6Nm correction cap or trust region. Actual amplitude and
slew intersect;300Nm/s at1ms produces a.6Nm-wide interval for that joint.
Wrist amplitude is±40Nm, far from these sub-Nm torques. The.005Nm finite-
difference stencil is a numerical derivative step, not an input bound.

Matched historical `actual_radial_plus_2N` (same phase/link5/profile) completes
240Track ticks:33meaningful corrections, peak.466224Nm, qdot7 range
[−.314945,−.084148]rad/s, tau7 aboutzero, Hmin8mJ. Direction-dependent power
rows and resulting internal torque differ; gain/force magnitude alone does
not explain failure. Raw matched comparison is`branch_audit/radial_success_comparison.json`.

## B. Optional speed gate implemented; actual A/B results

`DemoConfig.tool_speed_m_s` defaults.2 for reproducible legacy behavior;
**None disables its acceptance row**, with no substitute Cartesian threshold.
`dual_fast_step.py:65–82,270–295` centralizes configuration/telemetry and omits
only the speed row. Both predictor FD and native validation use it. The same
option reaches continuous queues/common Brake+Yield, Recover, direct-wrench
stress admission/candidate/prefix/screen, and evidence verdicts. Speed remains
logged. Route identity hashes common/prefix limits; cache repr(config) splits
policies. Mutation and same-source cache-separation tests pass.

Joint2rad/s, joint/workspace,15N ceiling, actuator amplitude/slew, physical
account zero floors and termination handoff.03rad/s remain. Track force floor
isNone in BOTH comparison arms. SEARCH/contact/capture logic is separate.
No independent error-envelope formula used.2; its former effect on reserves
was rejecting native trajectories. Removal supplies no new uniform uncertainty,
intersample or unknown-input guarantee. Fixed piY is unchanged bias−20Mv;
no separate soft-Yield desired-speed saturation was found/modified.

### Frozen historical reconstruction

The canonical128-file archived source/model reproduces all53 native arrays
byte-exactly (NaNs in explicitly unknown storage/prediction arrays included).
`branch_audit/frozen_speed2x_replay/rejected_branches/046/` preserves the
rejected branch before certificate truncation:

actual root16.295 →10future Track commands →successor16.305 →held1ms →fixed
damping Brake. Future Track speed already rises.066675→.090224m/s, rather
than equaling the earlier actual Track mean.046052m/s. At first Brake, joint1
requests+6.040542Nm after−10.945135Nm, but slew realizes only−10.645135Nm;
joint3 requests+2.570024 but receives−5.298806Nm. Large opposing joint motions
continue during reversal. First old crossing16.3145s has WORLD TCP velocity
(.032267,−.198256,.014779)m/s, norm.201407221m/s. Fn first reaches0 at16.30725s.
This is mainly table-plane motion, not a frame/unit error or simply vertical
rebound. All eight duration choices share the early fixed law and fail there.
Actual cached fallback never executes this future and peaks at.0836364m/s.
No exclusive causal share for gravity/contact unloading is asserted without
an ablation. This is a tested policy-family limitation, not physical impossibility.

### Current-code controlled pairs

Each speed uses its own controlled HOME-to-phase source;1.5× is not a changed
reference at the failed2× state. Source+inputs+all other settings are identical
WITHIN each pair:10N/200mm, original3J initial E/8J cap and8mJ H, direct +Y.2N
link5 force window.02s delay/.05rise/.10hold/.05release. Whole-actuator-work
accounting is deliberately retained for these historical-source comparisons;
the separate active profile below exercises current gravity settlement.

| Speed/policy | Actual Track | Actual result / first rejected future | Actual min E/H |
|---|---:|---|---:|
|2×, old enabled|100ms|verified fallback; speed16.3145s|2.716895J /7.049832mJ|
|2×, disabled|100ms|same fallback; joint5 speed16.31675s|2.716895J /7.049832mJ|
|1.5×, old enabled|600ms|Track completes;380ms after force release|2.865968J /7.145405mJ|
|1.5×, disabled|600ms|same completed Track|2.865968J /7.145405mJ|

Both pairs have53/53byte-identical actual native arrays. Disabling the gate
does not admit an extra2× Track command: the same future reaches joint5
qdot=−2.004152565rad/s2.25ms later. The first40native tail nodes match exactly
between policies. First-crossing / finite saved rejected-prefix peak speeds:
old.201407/.205342m/s; new.214949/.216084m/s. These are hypothetical rejected
prefixes, NOT executed motion or completed2.5s tails. All eight durations
reproduce each first failure. At the rejection, E/H remain2.735171J/7.625295mJ
(old) and2.720526J/7.607763mJ(new); neither is bank exhaustion.

Actually executed2× force Track range8.504–12.494N, RMSerror.671360N; joint
speed peak1.68318rad/s; TCPpeak.083636m/s.1.5× Track range9.664–10.119N,
RMSerror.067610N, pathRMS1.053mm, TCPpeak.038919m/s, jointpeak.162060rad/s.
Both maintain upperforce/workspace/actuation/floors; native E/H jump closure
≤2.23e−16/8.68e−19J. Brake/Yield are not10N tracking modes. These short direct
fixtures observe release/settling; they do not implement integrated paid Recover.
An outcome`pass` means verified finite execution/protection, not2× task success.

## C. Expanded synchronous wall timing

Five serial instrumented runs: four A/B runs plus a fresh current Stage13
S5_D1 gravity-settled source-initialized component with speed gate disabled.
Total2354prospective decisions; discarded/replanned forecasts are explicitly
included, not relabeled applied ticks. Raw ns wall/CPU nested spans, actual
commit-block intervals and per-decision data are in each`timing/` directory.
Inclusive durations overlap; rank/sum EXCLUSIVE durations only.

AppleM4/10CPU/16GiB, macOS26.2; Python3.13.5, MuJoCo3.15.0,
NumPy2.5.4/SciPy1.18.1/OSQP1.1.3. Actual process thread count1→5 immediately
after HiGHS, although OMP/BLAS thread env=1. HiGHS default threads=0(auto),
parallel=choose; no backend option was changed. Individual backend pool size
is not exposed by this installed Python API. Unrelated OS load remained.

Current Stage13 component:1.706s actual simulated horizon/190.93s runner wall,
255actual ticks correction>.01Nm; actual Hguard61.485s; minE1.699750J,
minH1.131477mJ, native force≤9.99185N, joint speed≤.128953rad/s. Finite applied
prefix valid, no first failure; observation ends inBrake, so no executed full
strict Yield/paid Recover claim. Legacy full-mission`passed=false` is expected
for this short component, not a failure of its verified prefix.

| Current Stage13 component timing [ms] | n | median /p95 /p99 /max |
|---|---:|---:|
|Nominal candidate|398|2.420 /2.859 /2.918 /3.848|
|Active>.01Nm candidate|255|17.735 /18.485 /18.746 /18.903|
|FD matrix construction|256|12.674 /12.941 /13.046 /13.197|
|HiGHS LP call|256|.822 /1.073 /1.145 /1.449|
|OSQP solve call only|256|.630 /.723 /.834 /.839|
|Complete solver candidate|256|1.973 /2.365 /2.532 /3.004|
|Full synchronous cache/successor build|35|5082.772 /5201.317 /5281.915 /5310.017|

Those256solver calls all exceed1ms;98exceed2ms, whereas OSQP solve alone has
zero1ms exceedances. Complete candidate/build/verification/block work does
not meet those reference budgets. Counts and mean/median/p95/p99/max for every
category, including model/state/kinematics, actual settlement, supervisor,
native execution, logging, cold/warm calls, are inMETRICS/rawtiming summaries.
This is not a deployed deadline monitor: virtual time pauses during planning.

Across the five runs, recorded exclusive work is358.9168s: hypothetical native
replay202.9872s(56.56%), backup-plan own work42.3292s(11.79%), replay-model setup
23.6668s(6.59%). The same source’s2× paths include three bounded numerical-retry
candidates each, maxima565.729/542.157ms in complete candidate processing;
these are rare mirrored observations, not a reliable p99 or genuine hard LP
infeasibility. Successor rejection is separately recorded. Genuine hard-empty
and native-candidate-rejection end-to-end timing remain unprofiled categories.

Actual block-amortized wall cost is12.35/12.16ms per fast step for2×on/off
(mostly executed fallback),77.62/76.47ms for1.5×Track,111.69ms forcurrent active
component. These mix admission, native commit and cold work across varying
block lengths; they are NOT individual1ms sample-to-command deadlines.
The implementation is synchronous offline;100Hz reserve packets extract
already-certified remaining prefix maxima with virtual2/3ms delivery. There
is no asynchronous wall-clock backup worker whose freshness rate was proved.

An identical serial uninstrumented1.5×off run gives41.9033s versus46.0494s
instrumented,53/53native arrays byte-exact. The~9.9% wall difference includes
host variation and is not subtracted from measurements. Valid profiles have
zero instrumentation metadata errors. A first partial profiler prototype
hit an ndarray.data metadata bug; retained`ab/speed2_on` is explicitly excluded.
Its replacement`speed2_on_v2` and all other valid profiles use the fixed tracer.
Checkpoint1future-known nominal fixture is also excluded.

Measured optimization priority is exact native-tail/prefix reuse and immutable
model lifecycle, then FD construction; solver swapping cannot remove the
dominant continuation work. Shared-piY duration trials have identical early
commands, and queue prefixes are replayed both to locate successor and in
certification. Reuse must bind exact state/banks/caps/input/queue/model/policy
and preserve every prefix/terminal check. Reported category totals are upper
bounds on removable cost, not measured speedup estimates. No optimization,
tolerance change, forced event, joint-bound relaxation or controller redesign
was made here. No uniform/realtime/hardware-readiness claim.

## Validation and next checkpoint

Targeted policy6tests and tracer6tests pass, including real native>.2m/s
enabled-reject/disabled-accept parity, unchanged other hard rows, legacy mode,
Track/Recover/direct propagation, cache/config mismatch and fail-open tracing.
Full regression: `python -m pytest -q` →**913 passed in475.79s**. Command/output
is linked inARTIFACTS and final validation record; `git diff --check` is clean.
Plots are`plots_v2/`: historical_joint7_branches.png,
historical_2x_rejected_successor.png,runtime_exclusive_and_medians.png;
all were visually inspected. No new videos were needed.

Remaining: end-to-end hard-infeasible/native-rejection/watchdog timing if the
supervisor needs those categories, and current whole-from-admission repeats
of allthree historicalA cases beyond established exact-state counterfactuals.
The2×failure after removing the cap is a retained joint-speed/policy-family
boundary; no constraint weakening is proposed as a substitute for diagnosis.
