# Stage 4B: finite continuous native KUKA demonstration

Base: `a36032b53ac404fe3662c56741aa28010867140f`, branch
`research/kuka-dual-ledger-stage1-20261118`. All changes are local to the
continuing isolated worktree. The accepted Stage 1–4A modules/replays remain
available. The final local run completed all declared finite checks. Supervisor visual
review and the separate boundary sweeps remain pending; this is not a general
passivity/realtime/indefinite-contact certificate.


## Final continuous result

`results/stage4b-continuous-attempt6-20261118/` contains ONE continuous native
trajectory: t=12.000→65.791 s (53.791 s), 53,791 fast steps /215,164 native
substeps. No case stitching, pose imposition or in-run account reset occurred.
The saved initial snapshot is an actual on-circle state after separate warmup.
Native timestamps below are the video clocks (subtract12 s for clip-relative).

| Phase | Actual evidence |
|---|---|
| Nominal12→24 s | 2.000448 measured turns; B_H exactly4.2 mJ without contact/payment. First clean nominal cycle spends.237150 J in6 s (−.039525 J/s); startup upper spill is separate. |
| Weak24→24.6 s | 600 ms Track; zero QP deviation. |
| Medium24.8→25.4 s | Track throughout;285 ms with max-joint correction> .01 Nm, peak.304369 Nm. |
| Strong25.6 s onward |108 corrected Track milliseconds before raw H guard25.744 s; peak.348752 Nm;6 committed pending ticks,1 ms held Delay,80 ms Brake; fixed Yield25.831 s. |
| Paid recovery |99 contact-free transfers totaling2.944303 mJ; Recover29.131→measuredTrack31.231 s; no contact payment or account-jump error beyond2.22e-16 J. |
| Late numerical fallback |At63.210 s an UNAPPLIED future63.212 s QP failed level2 at both30000 and300000 iterations. A valid stored continuation started Brake; this is not hard infeasibility or a raw-E-initiated initial Brake. |
| Real controller guard |At63.221 s, actual b_E=.135180084 J <= raw R_E+eta_E=.135430637 J, with R_E=.120430637 J, eta_E=.015 J, sample age11 ms. This permanently latched terminal destination WHILE already braking. |
| Terminal observation |Same fixed piY, no QP:63.291→65.791 s, including another bounded input and quiet settling. No payment, Track or Recover after latch. |

All resolved ledger/geometry/actuator checks pass. Actual minimum b_E is
**.019777186 J** (physical Ec minimum1.019777186 J, Emin1 J); minimum B_H is
**.001112404 J**. Final B_H=.005843037 J. Maximum ledger closure error is
9.06e-14 J. Actual W_a=1.804072476 J, signed outgoing W_H=.001301266 J,
controller upper spill1.173206034 J, paid transfer.002944303 J; all credits0.
Both accounting identities close, with no lower clamp or fictional drain.

The same fixed piY is measurably movable in both cases. Exact2.5 s same-entry
input counterfactuals give `max||x_with-x_without_secondary||` **1.216096 mm**
ordinary / **1.194141 mm** terminal, exceeding the predeclared1 mm test.
Actual peak movement is2.742106 /1.489352 mm; the vector comparison, not a
subtraction of scalar peak magnitudes, removes coasting/previous-contact
history. Counterfactuals also pass their finite physical/ledger checks; they
are separate input-coverage replays, not full closed-loop ablations.
Ordinary Yield maximum positive outgoing p_H=2.03319e-11 W and gross positive
work8.25156e-14 J, below the named1e-7 W tolerance; terminal values are0.
Do not round the ordinary numerical positive work to identically zero.

Recover intentionally permits a verified normal approach: this run has
532.25 ms Fn=0 during Recover (29.131→31.231 s). This is distinct from the
accepted Stage4A seed's130.5 ms loss. Normal force is gradually restored before
the sustained100 ms measured handoff. First post-Recover cycle is a transient;
steady later cycles spend about.237 J/turn. There is no claim of uninterrupted
wiping force during Yield/approach.

The genuine late numerical solver failure remains a limitation of the demo.
The mission demonstrates valid fallback followed by a real E-reserve latch,
not a fault-free E-guard-first shutdown. Boundary/conditioning review is the
next supervisor stage. Finite locally verified behavior is not external final
acceptance. The full movie, contiguous0.1x interaction detail, plot and compact
review package are listed in the final artifact manifest.

Measured native-harness wall time is928.482 s (about.05793 simulation s/wall s),
including warmup/planning/verification/logging, excluding subsequent rendering
and counterfactual postprocessing. Virtual1kHz/100Hz is not a realtime claim.
There were144 unique joint-tail builds for53,791 fast steps; exact cache hits0
(no stale scalar reuse). Applied noncheap-row means: FD11.31 ms, solver4.13 ms,
truth-step verification.792 ms. Full427 regressions and final102 focused
checks passed; final visualization refinements have18 focused passes.

## Reproduction

From this worktree, with the existing environment:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.continuous_demo --out results/stage4b-NEW
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.continuous_demo_diagnostics --results results/stage4b-NEW --outdir results/stage4b-NEW/diagnostics
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.continuous_demo_visuals --results results/stage4b-NEW --out results/stage4b-NEW/continuous_demo.mp4
```

Use a new output directory. `--interaction-probe` is an independent short
on-cycle-start experiment (push clocks 0/.8/1.6 s), **not** the complete nominal
turns demonstration. `--nominal-only SECONDS` is a separate baseline probe.
These diagnostic-only modes retain the full-demo evaluator and may exit2
because omitted turns/terminal goals are false: inspect `first_failure`,
`prefix_verified`, and the relevant phase checks rather than calling them full
passes. The default full-demo command exits0 only on all declared goals.
Each run saves its declared config, initial augmented physical state, runner
source/hash inventory, native physical rows, fast supervisor rows, events,
rejected proposals, paid jumps and summary. No in-run state/bank reset occurs.

## Physical and computational contract

The actual plant uses native MuJoCo integration at .25 ms, with actual applied
joint torque after amplitude/slew processing, independently known hand force
at the body-fixed non-EE `link5` point, and native measured task force. The
candidate predictor has normal `solref=.021 s` versus plant `.020 s`; the
independent original-model replay is explicitly simulation truth, not the
mismatched controller predictor. The native derivative discrepancy of the local
smooth-branch HOCBF remains disclosed. Finite resolved replay, not an analytic
invariance or arbitrary-contact/realtime claim, admits applied steps.

`P_a=tau_a^T qdot`, `p_H=-f_H^T J_H qdot` (outgoing positive),
`bdot_E=-P_a-o_E`, `Bdot_H=-p_H-o_H`, with `c_T=c_R=0`.
Native contact dissipation/storage are not certified or refunded. Negative
actual motor work can regenerate the controller bank and spill at its cap;
human input can recharge/spill the human bank. Paid replenishment alone jumps
`(b_E,B_H)` to `(b_E-Delta,B_H+Delta)` and is checked for exact conservation.
There is no floor clipping, elastic/model credit, or hidden source.

The explicit initial on-cycle budget is configured once after a separately
reproduced 12 s native warmup. Initial controller budget/cap is 3 J above the
1 J physical storage floor; initial human budget 4.2 mJ, cap 6 mJ. Thus controller
capacity is 500 times the human cap. The first on-cycle half-turn has real
upper spill, reported separately from steady complete-cycle drain. Zero human
force with no payment leaves the human bank bit-identically unchanged.

Virtual fast/slow rates are 1 kHz/100 Hz with alternating 2/3 ms delivery delay.
Raw guard priority is controller first, using paired common-trajectory reserves
plus distinct empirical margins (15 mJ controller, 1.15 mJ human). QP shaping clips
toward raw at 5 J/s and 10 microjoule/s respectively; these are exogenous shaping
coefficients, never physical floors. HOCBF lambdas are (4,4)/s; controller lambda
200/s. Margins have no uniform uncertainty/asynchrony proof.

Every admitted prefix has an exact native continuation through its queued/
held commands, 80 ms common Brake and the same fixed `piY` for both ordinary and
terminal Yield. The 2.5 s fixed-Yield horizon includes a declared bounded
secondary upward anchor push (K=40 N/m, D=5 Ns/m, 5→10 mm anchor offset), then
quiet settling. It is a known contingent script: its future start is rebased
before activation while Track continues; it becomes actual committed input
when Brake/Yield dispatches. It is included in both account reserves. No claim
covers indefinite/uncontrolled pushing. The tested positive outgoing Yield
power tolerance remains 1e-7 W; positive work is separately reported.

## Affordable exact execution

`demo_runtime` executes an owned native clone, rechecks every native state,
applied torque, hand/task force and ledger prefix against its certificate,
then atomically commits only if the public model/state/reference/hand/queue
remain unchanged. No opaque callback or graph sharing is accepted. Rejection
cannot advance the actual plant. Exact model/signature checks occur per batch,
not thousands of redundant full-model hashes per millisecond. Exact cached
proof identity includes augmented state, reference/controller, queue, hand,
model and configuration. A reserve scalar alone never authorizes a successor.

Long queues are accepted only for independently checked zero-slack/zero-torque
correction optima with no guard. The first nonzero candidate request shortens
the queue at the unchanged actual source; long zero-only queues shorten 1000→100→10 ms before any failed
proposal can become a dispatch; active QP queues align to the 10 ms
slow grid. Every actual fast guard still runs on settled same-time balances;
after a guard, previously committed commands are explicitly pending and new
reference/QP work stops. A failed future proposal is distinguished from a
failed/applied tick. The optional numerical retry reruns the **same** affine
QP once up to 300000 OSQP iterations only after max-iteration failure, retaining
all original rows, objective and tolerances; both attempts/timings remain logged.
It is not a watchdog or relaxation. Explicit Stage 3 fault tests remain intact.

## Recovery and visualization

Ordinary recovery requires independently evaluated continuous no-contact dwell
(.3 s), plus clearance of already committed future hand windows. It never
infers clearance from zero power. Paid target is 5.5 mJ at at most .003 J/s,
whole-plan funding/termination reserve and post-jump admission are rechecked.
The connector uses actual start x/v/a, 1.2 s quintic/force ramp, verified normal
approach if necessary, then the accepted measured 100 ms handoff tolerances.
The documented Stage 4A 130.5 ms approach contact loss remains an accepted
separate fixture result; each new run reports its actual contact-loss duration.
Terminal latch forbids all further payments/restarts and uses the identical piY.

Playback uses actual saved native q and timestamps (MuJoCo kinematics/rendering,
no dynamics reconstruction), plus an actual-log diagnostic timeline. Display
frames are sampled at 20 fps from the 1 kHz/4 kHz logs without pose interpolation;
video sampling is not a physical integration/acceptance rate. Any shortened or
segmented presentation must be explicitly labeled. The native renderer has been
verified locally; local AVFoundation H.264 encoding avoids installing software.
The same-entry piY counterfactual removes only the secondary push and checks
exact recorded coverage; its extra displacement isolates compliance from coast,
not an active-budget-benefit ablation or a second accepted main trajectory.

## Retained probes and negative evidence

These are development/independent prefixes, not full accepted demonstrations:

| Recorded run suffix | What the actual records establish |
|---|---|
| `applied-interaction-probe3` | Weak prefix valid; a future medium-input Yield power check exceeded 1e-7 W. Fixture halted before the new input step; this is not a physical ability to reject an external user. |
| `continuous-main-attempt1` | 5.1 s nominal/fallback prefix. A level-2 failure at future 17.539 s rejected the uncommitted proposal at 17.000 s; no scheduled push occurred. 1.173206 J real controller upper spill explains the early budget loss. |
| `budget-and-clearance-probe` | Weak 0, medium 265 meaningful corrected milliseconds; 0.1 s strong ramp caused numerical QP failure, not an H guard. Valid stored fallback and 2.913344 mJ paid Recovery returned to Track. |
| `smooth-strong-probe` | 0.25 s ramp gave 123 corrected Track milliseconds, then successor Brake stop-membership rejection; fallback and paid Recovery worked. It did not reach the requested H guard. |
| `continuous-main-attempt3` | Two nominal turns; medium 285 corrections, strong 124; successor Brake handoff speed .0348779 rad/s exceeded .03. A valid old suffix and paid Recovery were executed. Stopped afterward, with receipt. |
| `continuous-main-attempt4` | Independent confirmation: H guard 25.744 s, 108 prior corrected milliseconds, fixed Yield 25.831 s, then paid measured Recovery. Stopped afterward while the final improved-batching run continued. |
| `continuous-final-candidate` | 52.914 s fully resolved safe prefix: all three pushes and paid Recovery passed, then a non-contact short queue crossed a slow update and its shape stream differed. Rejected proposal used a valid suffix; subsequent NormalApproach failed an energy prefix. No terminal success is claimed. |
| `continuous-main-attempt2` | Preserved old-batching negative case: future numerical failure caused early fallback, later planned Recovery first failed an energy prefix. No terminal success is claimed. |

The captured 0.1 s-ramp QP is independently replayable using
`results/stage4b-captured-strong-qp-retry-20261118/reproduce_candidate.py`.
Its original 30000-iteration solve and identical 300000-iteration retry both
failed. The saved physical-state reconstruction matched q/v exactly, and the
soft-intercept reconstruction error was zero. It is not relabeled infeasible
or silently accepted. The smoother accepted-prefix corrections solved without
that retry.

Empirical margin selection is visible: in the prior actual .25 s-ramp trace,
minimum medium `B_H-R_H` was 1.438227 mJ; strong's last accepted sample reached
1.076306 mJ. The selected 1.15 mJ is between them. The independently confirmed
H-guard sample had `B_H=1.289391 mJ`, raw threshold 1.291890 mJ,
rate-limited QP threshold .137450 mJ, reserve order 1374 and age 4 ms.
Six previously committed milliseconds preceded 1 ms held Delay and 80 ms
Brake. Those torques remain explicitly queued; no new solve/reference update
occurs after the guard. `main4_guard_receipt.json` records this finite evidence,
not a uniform margin certificate.

## Independent branch commands (separate initial states/configurations)

The accepted component replays remain supported; these are not segments secretly
substituted into the continuous physical log:

```sh
# Short independent current interaction fixture; no two-turn claim:
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.continuous_demo --interaction-probe --out results/NEW_INTERACTION
# Prior finite on-cycle tests: weak/medium/strong/terminal or fault separation:
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage3_supervised_study --case terminal --out results/NEW_TERMINAL
# --case weak|medium|strong|hard|timeout|reject|zero selects another Stage 3 fixture.
# Accepted refill/rejoin and insufficient-funding/recontact branch replays:
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.recovery_study --out results/NEW_RECOVERY --case rejoin --seed results/stage4a-recovery-probe2-20261118/seed
# --case insufficient|recontact_fill|recontact_connector selects another Stage 4A fixture.
```

Each fixture logs bank flows, named thresholds, actual physical prefixes and
first failed constraint. Stage 3's genuine B_H=0 first debit cannot be saved;
its low-controller-budget pilot failure remains preserved. Stage 4A's naturally
reached versus component-only initial budgets are still distinguished. No new
boundary sweep or hardware run is part of this increment.

The late-budget clock correction applies to **all** short QP queues, not only
human-active ones. For example, a queue at 63.214 s ends after 6 ms at the next
slow boundary rather than crossing the unobserved update at 63.220 s. A new
queue then knows the timestamped update already scheduled by that tick. The
final declared controller margin is 15 mJ; the prior 5 mJ run rejected a future
shape mismatch with actual `b_E-R_E=12.465 mJ`. Neither physical balance was
changed. Full native checkpoints are written every 5 simulated seconds and on
exit; small actual-status checkpoints are written each batch, with a separate
`raw_saved_through_s` watermark. This I/O change does not alter physics/gates.
