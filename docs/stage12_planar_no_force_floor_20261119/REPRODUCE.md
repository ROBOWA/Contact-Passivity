# Stage12 short reproductions

Working directory:
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
Use new output names; retain the existing Stage11 data and branch history.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
```

Reconstruct the actual pre-third physical/controller/settled-bank state. This
is explicitly archived-state provenance, not a newly applied outcome:

```sh
caffeinate -i "$PY" -m kuka_table_sim.stage12_anchor \
  --source results/stage11_gravity_proximal_20261119/continuous_gravity_link4 \
  --time 60.879 --out results/NEW_stage12_anchor
```

New original-phase inward planar experiment (the primary short playback):

```sh
caffeinate -i "$PY" -m kuka_table_sim.stage12_study \
  --anchor results/NEW_stage12_anchor/anchor.npz \
  --policy world --direction -.7071067811865475 .7071067811865475 0 \
  --maximum-s 7 --out results/NEW_stage12_inward
```

Matched prior-direction floor comparison: use the same anchor and default
K120/D15/.25-.8-.25 window, once with `--keep-track-floor` and once without.
The kept-floor diagnostic intentionally stops after2s, not after full Recover:

```sh
"$PY" -m kuka_table_sim.stage12_study --anchor results/NEW_stage12_anchor/anchor.npz \
  --keep-track-floor --maximum-s 2 --out results/NEW_stage12_floor6
"$PY" -m kuka_table_sim.stage12_study --anchor results/NEW_stage12_anchor/anchor.npz \
  --maximum-s 7 --out results/NEW_stage12_floor_off
```

Other actual commands are recorded beside each run in
`results/stage12_planar_no_force_floor_20261119/*_invocation.json`, with all
executed-source hashes and frozen copies. Important distinct cases:

- `--policy opposition --K 180 --D 22.5 --hold 1.2 --maximum-s 4`.
- `--policy opposition --ramp .75 --hold 1.5 --maximum-s 9`: deliberately
  retained failed fixture at the finite2.5s Yield certificate end; no H guard.
- Phase50: reconstruct source time50.0 into a different anchor, then
  `--policy world --direction .7071067811865475 .7071067811865475 0 --hold 1.2 --maximum-s 7.5`.
  Its actual starting bank/state/phase differ and must be disclosed.

Independent saved-data audit and plot/playback (no new dynamics):

```sh
RUN=results/NEW_stage12_inward
"$PY" -m kuka_table_sim.stage12_evidence audit --results "$RUN" \
  --model "$RUN/native_model.mjb" --out "$RUN/audit_reproduction.json"
"$PY" -m kuka_table_sim.stage12_visuals --results "$RUN" \
  --model "$RUN/native_model.mjb" --out results/NEW_stage12_video.mp4 \
  --plot results/NEW_stage12_DIAGNOSTIC.png
```

Video and plot must use different stems because both have JSON metadata.
The new preflight rejects a collision before touching outputs. The initial
same-stem visualization metadata error is retained among diagnostic outputs;
only the newly encoded `primary_verified` playback is authoritative.

Canonical130-test invocation:

```sh
"$PY" -m pytest -q tests/test_stage12_*.py tests/test_dual_fast_step.py \
  tests/test_recovery_certificate.py tests/test_stage9_study.py \
  tests/test_stage7_inactive_port.py tests/test_stage11_gravity_routes.py \
  tests/test_stage9_evidence.py tests/test_stage11_evidence.py
```

The recorded run passed130 in31.22s. A later render-only filename-preflight
test increases current collection by one; its result is separately recorded.
No93s full-mission reproduction, hardware operation, upload or push is needed.
