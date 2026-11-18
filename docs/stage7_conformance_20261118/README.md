# Stage 7 — inactive-port and QP-activation conformance

**Targeted fixes verified; full unchanged scenario is NOT accepted. See
[result.md](result.md) for the reproduced NormalApproach blocker. Stage 6 remains
the accepted full-run baseline.**

Starting accepted HEAD: `55de11b84fa8f727423e2bdb853dfa7142da9aa7`.
Branch: `research/kuka-dual-ledger-stage1-20261118`.
Worktree: `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
Stage 5/6 commits and accepted artifacts remain historical. No physical/numeric
limits, gains, margins, budgets, input parameters, phase settings, pending delay,
fixed Brake/Yield policy or scenario configuration are retuned.

The source is the supplied authoritative transcription of the nine-page PDF,
SHA256 `51b86ef9c1f60791f37c16ced8fe6a8581b17c507663c89645e5e624e49473fd`.
This identifies the supplied source; it is not a claim that PDF bytes were
received or independently hashed on this Mac.

## Targeted changes

| Requirement | Implementation |
|---|---|
| Inactive human Eq. 10/14 | `human_activity.human_branch_status` uses supported current-time model/activity windows. `FastReplay` and `DirectFastReplay` mark inapplicable human rows explicitly. The QP omits both that row and its auxiliary variable, then reports inactive sigmaH **exactly zero**. |
| Zero-power active contact | Inclusive onset/release endpoints, active zero-force or zero-power states and unknown/stale callbacks retain the row. Zero force/power never establishes inactivity. |
| Physical human work | All native human debit prefixes, original-plant replay, zero floors and joint successor continuation remain unchanged. A currently inactive soft row does not excuse a future onset's debit. |
| Eq. 18 entry | First actual QP activation initializes **both** shaped values to newest raw values, after settlement/packet/E/H guards. Normal active ticks limit once by gamma*Ts. No initialization for mere packets or active Recover→Track. |
| Non-QP modes/submodes | Freeze shaping and suspend QP; explicit Recover suspension is supported. Yield→Recover and suspended→active use entry initialization. Guard ticks never activate QP. |
| Forecasts/snapshots | Clones carry activation/time/action flags. Main/direct proposal forecasts, preflight, conditional recovery and component seed callers use the same contract. Logs distinguish activation, limiter and suspension. |
| Numeric objective | Reuses the Stage 6 lexicographic solver/recovery with unchanged hard rows, objective, tolerances and caps. New saved matrices carry Boolean applicability; old archives without it retain their original interpretation. |

See `inactive_contract.md`, `shaping_contract.md`, and
`baseline_and_crosswalk.md` for precise functions, tests and remaining scope.

## Before/after evidence

Frozen Stage 6 (76 tracked package files saved from Git, no live imports):
`results/stage7_conformance_20261118/baseline_before/`.
Five expected conformance failures and six existing contracts were reproduced.
Matching new probes: **11/11 pass**, with zero physical integration steps.
For example, BH=.01 below shaped thetaH=.02 with no human model previously
required sigmaH approximately 1.0000000033; it now returns exact zero. Initial
and Yield→Recover activation now equal the actual raw pair [.101,.00101].
Active zero-power/onset rows, packet limiter, E priority and Recover→Track
retention remain checked. `before_after_comparison.json` joins every case.

Focused validation also covers supported spring/composite/direct world/body
ports, unknown stale activity, actual future native debit rejection, controller
lex objective parity, saved Boolean masks and unchanged legacy matrix replay.
The old continuous-prefix test that demanded correction from a nonexistent
human port was corrected to use an always-applicable controller row, while a
new test explicitly proves the inactive stale-H threshold does not shorten a
zero-optimum queue. This is a normative expectation change, not dropped coverage.

## First integration attempt and recovered ordering bug

`results/stage7_conformance_20261118/continuous_default/` is preserved as a
**failed first attempt**, not overwritten or called an accepted demonstration.
It recorded 16.210 s of verified actual prefixes, reaching ordinary Yield with
positive banks, but initially dispatched a fallback from actual 25.810 s after
an uncommitted future QP failed at 25.814 s. A subsequent unissued recovery
proposal also failed its physical native-prefix gate. Neither rejected proposal
was physically applied.

Causal diagnosis reconstructed 55,240 past native steps bitwise, requested
nominal torque error zero. Crucially, already queued packet 1381 is available
at **25.813 s** and raises raw thetaH to **.001494167426 J** while predicted
settled BH is **.001365915850 J**. Thus the real H guard must precede the failed
future QP. The later 25.814 s matrix really is hard-infeasible (physical lower
force rows require 6 N with zero gradient and a zero-force center), but it is
outside the QP-active interval. It must not be used to reject the earlier valid
prefix before the known guard.

The in-scope offline fix stops a newly proposed, **uncommitted** prefix before
that known raw guard, then verifies its joint tail. It does not shorten an
already committed queue, change thresholds or force a mode event. The next
actual fast tick receives/tests the packet and dispatches the guard itself.
The three preceding torques are identical; the joint tail is feasible, with
minimum banks 1.845293/.000946825 J. The added forecast tests ensure no QP is
formed on a known future guard tick, including E-first simultaneous guards.

Exact sources, matrices, Phase-I diagnostics and commands:
`first_failure_diagnostic.md` and
`results/stage7_conformance_20261118/{first_failure_diagnostic_final,guard_fixed_anchor}`.

## Unchanged-scenario rerun

New run: `results/stage7_conformance_20261118/continuous_guard_ordered/`.
It starts from the original configured initial state, not from any diagnostic
anchor. Both attempts have their own source bundles/provenance. The first run
and all Stage 6 outputs remain intact.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.continuous_demo --out results/NEW_stage7_default
$PY -m pytest -q tests/test_stage7_*.py tests/test_continuous_demo.py
$PY -m pytest -q
$PY -m kuka_table_sim.stage7_evidence --run results/stage7_conformance_20261118/continuous_guard_ordered --out /tmp/NEW_stage7_evidence.json
```

Use fresh output paths. Final mode/ledger/compliance checks, first divergence,
visual parity decision, artifact hashes and local commits are recorded in
[result.md](result.md) and the evidence receipt. Recovery and later E-first/terminal
phases were not reached and are not claimed passed. New video/plots are required if relevant physical or
shaping/event data differ; identical inspected Stage 6 visuals may only be
reused with exact parity evidence.

Native contact-storage/dissipation certification, continuous invariance, uniform
async/intersample/uncertainty bounds, robust arbitrary-human recovery, realtime
capability and indefinite terminal behavior remain deferred. Credits remain
zero. Full pending-prefix+Brake/Yield reserve is not mislabeled an instantaneous
Brake-only guarantee. The approved terminal override stays the same fixed piY,
permanently latched with no paid refill/rejoin. No hardware, push or publication.
