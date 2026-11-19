# Stage 10 / 增强交互与有限边界研究

Preserved baseline: local commit `3d38cc1a5dd6f0dda37670fae7e5d0dd59822d67`,
`results/stage9_constant_rounds_20261119/continuous_three_rounds`.
That strict continuous run and its original video are complete; Stage10 uses
new paths and an opt-in input factory. Nothing is pushed or run on hardware.

## Reproduction

Worktree:
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
Use `/Users/carl/code/contactPassivity/.venv/bin/python` (abbreviated `PY` below).
Every runner refuses to overwrite an existing output directory; choose a fresh
output name when repeating an experiment. `caffeinate -i` is scoped to its worker.

The selected full mission command is:

```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 caffeinate -i "$PY" -m kuka_table_sim.stage10_enhanced --anchor-kind linear --K 400 --opposition-mm 1 --cross-mm 20 --ramp .15 --hold .1 --out results/stage10_enhanced_20261119/enhanced_three_rounds
```

The exact commanded circle is 200 mm diameter, 30 s period, constant Track force
10 N. Available admission energy is bE=3 J with upper capacity8 J; H starts at
its8 mJ cap. Only three gated primary windows are permitted. The independent
no-human dwell is300 ms; paid E→H rate is3 mJ/s. Existing actual actuator,
prefix floors, native contact/geometry and successor/queue verification remain
effective. The new input is a known moving spring–damper anchor, not an estimated
external force or a constant prescribed wrench. Its K/D/offset are not themselves
measured strength; see measured force statistics in the results.

The bounded opt-in Brake family is `.08,.12,.16,.24,.32,.64,1.2,1.6` seconds with
the existing fixed damping-derived law and unchanged `.03 rad/s` stop check.
Each duration still needs the entire paired native pending/Brake/Yield gate.
Shorter candidates rejected the first oblique input; no rejected command was
applied. Legacy Stage9 defaults and successful archived decisions are preserved.

For the exact-state component/shadow comparison:

```sh
"$PY" -m kuka_table_sim.stage10_anchor --source results/stage9_constant_rounds_20261119/continuous_three_rounds --out results/stage10_enhanced_20261119/anchor_medium
"$PY" -m kuka_table_sim.stage10_enhanced --anchor results/stage10_enhanced_20261119/anchor_medium/anchor.npz --anchor-kind linear --K 400 --opposition-mm 1 --cross-mm 20 --ramp .15 --hold .1 --out results/stage10_enhanced_20261119/oblique_probe6
"$PY" -m kuka_table_sim.stage10_enhanced --anchor results/stage10_enhanced_20261119/anchor_medium/anchor.npz --shadow --out results/stage10_enhanced_20261119/matched_shadow3
"$PY" -m kuka_table_sim.stage10_overlap --actual results/stage10_enhanced_20261119/oblique_probe6 --shadow results/stage10_enhanced_20261119/matched_shadow3 --out results/stage10_enhanced_20261119/probe6_analysis
```

The anchor is causally reconstructed from recorded **past** native inputs and
payments, with bitwise q/v/realized torque/settled balances and exact nominal
requests. Component probes have a fresh identical supervisor/contact timer and
initial common continuation, using the actual saved balances; they do not claim
to restore the original full supervisor state or to be a complete mission.
The full enhanced mission always starts from the original controlled HOME entry.

## Evidence interpretation

The selected component measured189 ms of contiguous actual applied QP correction
above.01 Nm while the TCP continued at18.75–20.37 mm/s. H was4.99–8 mJ at those
same samples, at least3.39 mJ above its raw switch. The phase-matched point
displacement was only.803 mm (cross projection.796 mm): the requested3 mm
simultaneous displacement was **not** achieved. Later Brake-versus-Track
divergence is excluded from this claim. Signed input is `fH·vH`, outgoing power
is `pH=-fH·vH`; a negative pH can legitimately recharge H up to cap and spill.
Same-state nominal actuator power is an accounting comparison, not a second run.

Stress screens and actually applied short supervisor replays are distinct.
Safety-protected fallback is not successful Track operation. A hypothetical
unissued candidate/tail violation is not an applied plant violation. The archived
BH=0 hard-infeasible example uses the historical20 mm fixture and is separately
labeled; it is not counted as a new200 mm experiment.

See [theory_crosswalk.md](theory_crosswalk.md) for exact source availability and
implemented versus missing estimator/uncertainty features. Native dissipation
credits remain zero. All conclusions are finite sampled offline simulation;
there is no uniform uncertainty, intersample, real-time or hardware guarantee.

The completed uninterrupted mission is93.681 simulated seconds. All40 saved
evidence checks and17 independent native checks pass. The actual H guard at
61.729s leads to Brake/Yield, full paid recovery at64.500s and Track rejoin at
67.000s. A fresh E reserve guard directly leaves Track at114.240s; permanent
TerminalYield is observed through116.861s, without payment or restart.

There are53 native screens,44 supervisor fixtures (including2 initial
zero-dispatch refusals) and8 separate candidate-only human-estimate tests.
The full regression passed802 tests; all current Stage10 focused tests pass
in two groups,49 runtime/audit and30 presentation/readout. These counts are
not independent statistical trials. See `validation_status.json` and its
hashed logs for the exact commands and scope.

The final public text is `RESULTS.md`, with `NUMERIC_APPENDIX.md`,
`report_data.json`, `cases.csv`, `seven_axis_summary.{csv,png}` and
`source_manifest.json` adjacent. The authoritative generated copy is
`results/stage10_report_20261119/final_snapshot5` at source commit
`4812a83` (the full SHA and hashes are recorded in the evidence).
Primary videos and original figures remain in
`results/stage10_visuals_20261119/enhanced_final/`; both videos have complete
decode QA, with additional encoded QP/guard/refill frames inspected.
Final delivery inventory is `results/stage10_enhanced_20261119/final_delivery_manifest.json`.
All artifacts are local; no upload, push or hardware execution occurred.
