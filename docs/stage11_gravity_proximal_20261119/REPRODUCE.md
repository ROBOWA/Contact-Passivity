# Reproduction / 复现

Run in `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`
on `research/kuka-dual-ledger-stage1-20261118`. Use the existing environment:

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
```

All output names must be new. The study saves the compiled native model,
actual source copies/hashes, configuration, initial physical/controller state,
input installation/onset records, native0.25ms work/pose/accounts, fast1ms
manager/actuator records and finite-horizon certificates. These are offline
simulation clocks, not wall-time deadlines or measured real-time performance.

## Continuous gravity-settled mission

The executed controller/source checkpoint is
`da70cb15d2445e77ee5ff0261592dc7e36172cef`. Later evidence-reader and explicit
legacy-fixture-refusal changes are recorded separately in the final commit.

```sh
caffeinate -i "$PY" -u -m kuka_table_sim.stage11_study \
  --K 200 --D 3 --opposition-fraction .5 \
  --ramp .2 --hold .4 --follow 1 --offset-mm 20 \
  --strong-scale 3 --maximum-s 95 \
  --out results/NEW_stage11_continuous
```

The controlled HOME entry physically enlarges the reference to radius100mm,
period30s, constant10N, before the one explicit mission admission of E3J/H8mJ.
Available caps remain8J/8mJ. The three planned primary input windows use the
same audited link4 material point. Actual later onsets require Track, a full
actual H bank, prior disengagement plus contiguous0.300s dwell, and valid joint
continuation/queue coverage. E-to-H payments are atomic and limited to3mJ/s.
No further human input is added for Yield or video production.

This protocol permits a healthy finite95s observation if no natural E guard
occurs. It neither forces a guard nor calls a rejected candidate an H guard.
Refer to the actual events and final report for the executed outcome.

## Matched proximal component and no-human reference

These explicitly re-admit E3J/H8mJ and fresh supervisor/dwell state at the
archived physical/controller anchor; they are not a restoration of its old
supervisor or accounts. The same initial NPZ and native model must match.

```sh
ANCHOR=results/stage10_enhanced_20261119/anchor_medium/anchor.npz
"$PY" -m kuka_table_sim.stage11_study --anchor "$ANCHOR" --shadow \
  --out results/NEW_stage11_shadow_link4
"$PY" -m kuka_table_sim.stage11_study --anchor "$ANCHOR" \
  --K 200 --D 3 --opposition-fraction .5 --ramp .2 --hold .4 \
  --follow 1 --offset-mm 20 --out results/NEW_stage11_link4_component
"$PY" -m kuka_table_sim.stage11_pair \
  --actual results/NEW_stage11_link4_component \
  --shadow results/NEW_stage11_shadow_link4 --out results/NEW_stage11_pair
```

The fairness comparison holds world offset direction, gains, timing and
following rule at the old link5 point; its own velocity/actual force differ.
See `PROXIMAL_COMPARISON.md`, rather than attributing all differences to link
location or presenting unmatched point trajectories as a causal ablation.

## Independent saved-data checks and native playback

Replace RUN with an actual output directory. Auditing and playback use saved
data and kinematics, not a new plant dynamics run. Output names must be new.

```sh
RUN=results/NEW_stage11_continuous
"$PY" -m kuka_table_sim.stage11_evidence audit --results "$RUN" \
  --model "$RUN/native_model.mjb" --out "$RUN/audit_reproduction.json"
"$PY" -m kuka_table_sim.stage11_evidence protocol --results "$RUN" \
  --out "$RUN/protocol_reproduction.json"
"$PY" -m kuka_table_sim.stage11_evidence compare --results "$RUN" \
  --seconds 30 --legacy results/stage10_enhanced_20261119/enhanced_three_rounds \
  --out results/NEW_stage11_first30_comparison
"$PY" -m kuka_table_sim.stage11_visuals --results "$RUN" \
  --model "$RUN/native_model.mjb" --out results/NEW_stage11_full.mp4
```

The old Stage10 commands/configurations remain selectable and unchanged by
default; `controller_accounting='actuator_work'` is still the default. The
new supported runner uses `gravity_settled`. The legacy direct-wrench adapter
and legacy Stage4A fixture explicitly refuse that new mode instead of silently
budgeting whole actuator power.

## Tests

```sh
"$PY" -m pytest -q tests/test_stage11_*.py
"$PY" -m pytest -q
```

The final RESULTS and manifest give exact completed counts, elapsed wall time,
artifact sizes/hashes and any remaining failed targets. Simulation evidence
is finite/native-node and assumes known model gravity/contact input. It is
not a native-contact energy decomposition, motor-regeneration measurement,
unknown-gravity/estimator robustness theorem, hardware test or safety claim.
