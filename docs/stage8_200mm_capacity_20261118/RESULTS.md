# Final exact 200 mm push/recovery result

**PASS in the declared finite simulation scope.** All three independent status
groups pass, including all36 requested full-sequence checks. This is ONE
uninterrupted actual native run, not a stitched digest or an inserted recovery
anchor. Exact command radius100 mm, diameter200 mm; period30 s and prescribed
linear speed20.943951 mm/s at the original centre.

| Actual event | Time [s] |
|---|---:|
| Admitted controlled on-circle setup |23.180|
| Completed first nominal lap / weak onset |53.180|
| Medium onset, remainsTrack |57.180|
| Strong onset |61.180|
| Genuine rawH guard, Track→Brake |61.322|
| Strict ordinaryYield |61.643|
| PaidRecover begins |64.963|
| Actual measured-capture Track handoff |68.463|
| Fresh rawE guard directly fromTrack |88.751|
| Strict permanentTerminalYield |88.872|
| End of2.5 s terminal observation |91.372|

Actual mission duration68.192 s. Weak:600 ticks inTrack withzero correction.
Medium:370 corrected ticks inTrack, peak.348060904 Nm. Strong:115 corrected
ticks, peak.317782576 Nm, then the genuineH guard. No candidate-failure
fallback event occurred in this final run. Candidate-profile trial rejections
remain recorded; only a completely verified candidate was dispatched.

## Accounting and physical evidence

Admission is **bE=3.0 J, Ec=4.0 J, BH=4.2 mJ**, not a deposit to capacity.
Available upper capacity8 J means absoluteEc cap9 J. Human cap remains6 mJ.
All credits remainzero; retained actual negative actuator work is the only
reason that capacity retains more energy. One nominal lap matches the frozen
chronological C8 ledger; no mid-run reset or energy injection occurs.

| Quantity | Actual result |
|---|---:|
| Minimum bE / BH |30.321729 /0.750584 mJ|
| Final bE / BH |30.321729 /5.819720 mJ|
| Signed actual actuator work |2.197175403 J|
| Controller upper spill |0.769071646 J|
| Paid transfer / count |3.431221685 mJ /115|
| Signed outgoing human work |1.811501780 mJ|
| Maximum ledger closure residual |5.46e−13 J|
| Peak normal force |11.693393 N (cap15 N)|
| Minimum Track force margin above6 N |1.759825 N|
| Peak tool speed |0.165833 m/s (cap.2)|
| Whole tool collision+visual footprint edge margin |40.839686 mm|
| Joint position / speed margins |0.071676 rad /0.939133 rad/s|
| Torque utilization |17.1705%|
| Peak slew |300 Nm/s, original numerical tolerance|

ActualnominalXY spans200.076025×200.055201 mm. The independent reader checks
all272,768 native settlements, actual signed work, upper spills, paid jumps,
zero floors, physical margins, source identity, packet timestamps/raw guards,
and unchanged fixedYield policy. Payments occur only in independently cleared
ordinaryYield; none occurs in contact or after the terminal latch. No task or
refund/recovery restart follows that latch.

OrdinaryYield maximum positive sampledpH is8.65e−11 W, positive work4.35e−13 J,
within the existing1e−7 W tolerance; terminal values arezero. Same-entry extra
trajectory displacement relative to a no-secondary-push counterfactual is
1.239823 mm ordinary /1.133487 mm terminal. This means max norm of the two
same-time trajectory difference, not subtraction of scalar peak deflections.
The known bounded input and2.5 s horizons delimit that compliance evidence.
The independently known human force acts at link5 local point(0,.04,.12) m;
its actual peak over this run is0.526287 N. Original spring/damper, anchor-offset
and physical-second ramp/hold/release settings are preserved; anchor bases are
recomputed from the actual200 mm geometry.

The reference connector66.681→67.881 has C2 position/phase/force joins;
actualCapture remains valid134 ms (required100 ms). Worst captured errors:
1.222 mm,2.999 mm/s,.006813 m/s²,.014602 N, inside unchanged tolerances.
All19,228 private planned native samples equal the applied recovery trace.
This describes reference smoothness and sampled capture, not global smooth
native contact acceleration or continuous/robust invariance.

## Permitted strategy refinement and preserved negative evidence

Original3 J-cap results, the original200 mm measurement lap, and the firstC8
quintic run remain archived. The firstC8 run safely fell back beforeH guard;
it is not relabelled a pass. Its exact causal rejected queue shows why the
quintic contact-force feedforward/slew combination could violate tool speed.
Shorter quintics failed the stopped-entry test. All those trials are retained.

The final opted-in `yield_damping` Brake uses EXACTLY the existing piY torque
request during deceleration. No gain, physical limit, guard margin, or Yield
law changes. It remainsBrake until the original.03 rad/s stop and power-entry
checks pass; positive output duringBrake is paid in the common paired reserve.
Both reserves come from one realized native trajectory, including pending
commands and all prefixes. The same fixedpiY serves ordinary and terminal
Yield. The legacyquintic strategy remains selectable and its default commands
and native traces are bit-identical in a component regression.

## Playback, scope and reproduction

- Full video: `results/stage8_200mm_capacity_20261118/visuals/capacity8_final_200mm.mp4`
- Time-course diagnostics: `visuals/capacity8_final_diagnostics/diagnostics.png`
- Same-scale actual40 mm vs200 mm XY: `visuals/final_40mm_vs_200mm_xy.png`
- Actual tape/config/events: `capacity8_yield_brake_attempt2/`
- Independent audit: `capacity8_attempt2_evidence_independent_final.json`

Generic legacy runner requiredtwo nominal laps. The user explicitly requested
one before the pushes. The200 mm wrapper now finalizes only that reporting
criterion AFTER every other physical/event check and the independent audit.
Exactlegacy summary/checkpoint backups and before/after hashes are retained;
all nine protected raw-data/config/source files are unchanged. There is no
new simulated sample or altered event. Future reproduction exits correctly
for this one-lap scope.

```sh
cd /Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118
PY=/Users/carl/code/contactPassivity/.venv/bin/python
caffeinate -i $PY -m kuka_table_sim.stage8_200mm_study --available-capacity-J 8 --maximum-s 180 --brake-strategy yield_damping --out results/NEW_capacity8_final
$PY -m pytest -q
```

The final controller regression suite passes596 tests; subsequent strict
one-lap reporting tests13/13 and recovery reference QA12/12 pass. Native video
is1280×720/20fps,1364/1364 decoded frames, uninterrupted68.2 s playback of
68.192 s simulation. Actual wall runtime1144.568 s is offline measured cost,
not a real-time result. No hardware, push, merge, publication or persistent
power preference changed. Native dissipation certification and uniform
uncertainty/asynchronous/intersample guarantees remain outside this study.

Video bytes: 9742571; SHA256 `026e2fc0d903596e8d098ab61fe77bd54f32727421079bd323d7284c9122a139`.
