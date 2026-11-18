# Final finite Stage 6 result

Solver revision: `3ed4632b9c8845ab9d2272fceb35f32409db9c21`.
Starting accepted revision: `ff1f28a036c9542bfaf5122e296c17803f3fc43c`.
The actual default runner, configuration, starting snapshot, main human timing,
model bias, margins, phase, limits, queue rules and fixed Yield policy are unchanged.
No late anchor was inserted into this uninterrupted run.

**Full default run passes; all 31 independent artifact gates pass.**
Source interval **12.000–65.821 s**, duration **53.821 s**; measured runner wall
**972.793 s**. This is offline simulation evidence, not a realtime deadline.

| Evidence | Measured result |
|---|---|
| Initial nominal motion | 2.00045 actual turns before contact |
| Weak input | No correction above 0.01 Nm; stays Track |
| Medium input | 285 corrected ticks, peak 0.304369 Nm; stays Track |
| Strong input | 108 corrected ticks, peak 0.348752 Nm, then H guard at 25.744 s |
| Paid recovery | 99 transfers, 2.944303 mJ total; uninterrupted Recover and Track rejoin |
| Fresh raw E guard | **63.236 s**, previous actual mode **Track**, guard mode **Brake** |
| Guard accounts | bE=0.131466739932 J; BH=0.0055 J |
| Guard raw threshold | thetaE=0.131741519908 J; crossing -274.780 microJ |
| Guard packet | Order 5123, sampled/sent 63.230 s, available/received 63.233 s; age 6 ms at guard |
| Physical fallback before E guard | **None**; no rejected-proposal fallback anywhere in new run |
| Strict permanent TerminalYield | Starts 63.321 s, observed 2.5 s; no paid transfer/restart after latch |
| Minimum available banks | bE **0.016675622666 J**, BH **0.001112404010 J**; both physical floors zero |
| Ledger closure | Maximum **9.05942e-14 J** |
| Fixed Yield response | Same-entry vector displacement vs no-secondary-input: ordinary **1.216096 mm**, terminal **1.193213 mm**, each above unchanged 1 mm criterion |
| Positive Yield power/work | Ordinary **2.03319e-11 W / 8.25156e-14 J**; terminal **0 / 0**, tolerance unchanged 1e-7 W |
| Actual contact force | 0–13.91510 N; upper margin 1.08490 N; Track lower margin 0.158106 N above 6 N |
| Torque/slew | Peak torque utilization 0.16443; slew reaches 300 Nm/s, minimum margin -1.14e-13 Nm/s from floating roundoff within existing tolerance |
| Joint/tool margins | Joint position 0.304254 rad; tool workspace 13.7208 mm; tool peak speed 0.0322624 m/s |
| Known force envelope | Observed human-force peak **0.524257 N**, specified link5 material point; finite scripted input only |

The guard acts immediately on the supervisor mode, with **four milliseconds
of already committed commands**, the original 1 ms held step and common 80 ms
Brake before strict piY. The full requested actuator queue was not separately
journaled: actual commands, pending/block indicators and verified prefix are
retained. The guard is not a zero-latency actuator switch.

Two committed numerical recoveries solve in two iterations each. Measured
repair totals are **11.420 ms** and **2.134 ms**; including the preserved failed
legacy attempts totals **565.465 ms** and **559.403 ms**. The second prospective
node is timestamped 63.237 s, but was computed in the committed block originating
at 63.230 s, before the guard. It executes as pending; there is no online QP
in Brake. Original nonlinear and successor checks are retained throughout.

All 50 native arrays match exactly for the first **204,840 samples**, before
**63.210 s**. First applied-torque/energy divergence is 63.210 s; first q/v
divergence is 63.21025 s. Old prospective 00/01 torques remain bit-identical,
but their old whole proposal was rejected at its source. Thus the new accepted
queue legitimately changes actual motion before the old future failure at
63.212 s. Historical full reproduction and failure files remain untouched.

The three main human episodes have identical timings. The terminal secondary
push remains scheduled by the unchanged **strict-Yield-entry + 0.5 s** rule:
its absolute start shifts from 63.791 to 63.821 s as a consequence of the new
entry. No human timing parameter was retuned; neither push precedes or causes
the E guard. Do not claim absolute-time identity of all later force arrays.
Natural BH recharge from human input is distinct from paid refill.

Ordinary-Yield actual scalar peak excursion is 2.742106 mm vs 2.742257 mm
without the secondary input. The 1.216096 mm criterion is the peak **vector
trajectory difference**, not subtraction of scalar excursion maxima. The
comparison is input/compliance coverage, not an active-budget-benefit trial.

Net actuator work is 1.807174 J, upper controller spill 1.173206 J and paid
transfer 0.002944303 J. Both spill and physical negative actuator work remain
explicit; there is no lower-floor clipping or in-run reset. Signed outgoing
human work is 0.001301441 J. Dissipation credits remain zero.

## Artifacts and commands

All paths are relative to the worktree:

* `results/stage6_solver_20261118/continuous_default_repaired/`: original data,
  commands, source/config hashes, events, attempts, banks, compliance traces.
* `results/stage6_solver_20261118/continuous_default_repaired_evidence.json`:
  31 checks, exact first differences, packets, solver metrics and physical margins.
* `results/stage6_solver_20261118/visuals/diagnostics/diagnostics.png`: fresh
  actual-data plot; title retains the inherited Stage4B renderer name, while
  data interval/source JSON identify the new Stage6 run.
* `results/stage6_solver_20261118/visuals/continuous_repaired.mp4`: uninterrupted
  recorded-pose native playback, **1280x720, 20 fps, 1,077/1,077 frames decoded**.
  Encoded duration 53.85 s rounds to a whole frame; exact actual timestamps
  are retained. Not a segmented digest or new simulation.
* `results/stage6_solver_20261118/visuals/event_qa/`: inspected decoded frames
  at 25.000, 26.500, 63.250 and 64.250 s; extraction source/receipt retained.

Movie: **8,086,075 bytes**, SHA256
`0f991a28131bf13971d43c5339ee455e390cda1405f68ad883b9915e2c72071e`.
Hashes for raw logs, plots, encoded video and source are in the artifact inventory.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.stage6_evidence --run results/stage6_solver_20261118/continuous_default_repaired --out /tmp/NEW_stage6_evidence.json
$PY -m pytest -q tests/test_stage6_lexicographic.py tests/test_dual_candidate_qp.py tests/test_demo_qp.py
$PY -m pytest -q
```

Validation: **478 full tests** (368.75 s), **29 focused tests**, three pure
reader checks, 31 artifact gates, complete video decode and four inspected event
frames. Frozen original failure, hard LP, level-1 bounds, independent dual
certificates and quick-window commands are linked in the main README.

The source audit's genuine Eq18/inactive-human-slack remainders are unchanged.
Exact PDF bytes were not received; its supplied transcription/hash are attributed
correctly. Native contact-storage/passivity certification, uniform uncertainty,
asynchronous/intersample guarantees, arbitrary-user safety, hardware readiness,
recursive feasibility and indefinite terminal behavior remain outside this
finite evidence. See `equation_crosswalk.md` and `final_review.md`.
