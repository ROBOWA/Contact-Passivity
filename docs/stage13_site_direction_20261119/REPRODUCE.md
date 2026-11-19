# Short-grid reproduction / 复现

Use the existing research worktree and environment. All outputs below must be
new; do not reset the branch or overwrite accepted Stage11/12/13 artifacts.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
```

The study reuses the exact existing Stage12 `anchor_prethird/anchor.npz` and
`anchor_phase50_v2/anchor.npz`, with their source proofs and actual E/H values.
There is no93s replay. Generate the physical surface catalog and frozen plan:

```sh
ROOT=results/NEW_stage13
"$PY" -m kuka_table_sim.stage13_sites --out "$ROOT/sites.json"
"$PY" -m kuka_table_sim.stage13_study --prepare --plan "$ROOT/plan.json"
```

The actual run launched S4_D1 first, then the remaining9 in three independent
subprocesses. Every case runs once; an existing case/log is preserved and is
not automatically retried. `caffeinate` is scoped to each actual child only.

```sh
caffeinate -i "$PY" -u -m kuka_table_sim.stage13_study \
  --plan "$ROOT/plan.json" --case S4_D1 > "$ROOT/S4_D1.log" 2>&1
"$PY" -u -m kuka_table_sim.stage13_batch --plan "$ROOT/plan.json" \
  --workers 3 --exclude S4_D1 > "$ROOT/batch.log" 2>&1
```

To run the entire new grid without the early representative, omit `--exclude`
and skip the separate S4_D1 command. The plan stores fixed common direction
vectors, actual three body/local points, source anchor/model hashes, matched
input parameters, case IDs, phase-control distinction and absolute run paths.
Each case additionally stores all actually executed Python-source copies and
hashes in its adjacent `*_sources/` / `*_invocation.json`.

Readback and the ONLY final compilation (no new dynamics):

```sh
"$PY" -m kuka_table_sim.stage13_evidence summarize --plan "$ROOT/plan.json" \
  --sites "$ROOT/sites.json" --out "$ROOT/case_table.json"
"$PY" -m kuka_table_sim.stage13_video --plan "$ROOT/plan.json" \
  --out "$ROOT/stage13_active_interactions.mp4" --work-dir "$ROOT/video_work" \
  --playback-rate .25 --force-tolerance-N .001
PYTHONPATH=. "$PY" docs/stage13_site_direction_20261119/verify_active_compilation.py \
  --plan "$ROOT/plan.json" --video "$ROOT/stage13_active_interactions.mp4" \
  --out "$ROOT/independent_frame_reproduction.json"
```

For the preserved actual results, the independent audit uses
`sites_verified.json`, which adds normal/envelope probes while keeping every
actual site/model/normal identical to the frozen plan's `sites.json`.
The frame readback checks every frame's native sample, known window, nonzero force, complete
step, model/site FK, E/H/raw and declared frame count. VISUAL_QA.md documents
the sequential encoded-index decoder; no event frames are inserted.

Tests used:

```sh
"$PY" -m pytest -q tests/test_stage13_*.py tests/test_stage12_force_floor.py \
  tests/test_stage12_planar.py tests/test_stage7_inactive_port.py
"$PY" -m pytest -q tests/test_stage13_*.py
```

Final results are47 passed/8.09s and22 passed/.79s respectively (overlapping
suites, not69 distinct tests). Actual native/port audits and1,030-frame encoded
QA are separate evidence. No hardware, push, upload or external communication.
