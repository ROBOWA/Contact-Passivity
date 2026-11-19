# Reproduction

Work from `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
Use `/Users/carl/code/contactPassivity/.venv/bin/python`; set PYTHONPATH=.
Outputs below must be NEW directories. Never overwrite accepted archives.

```sh
# Three exact archived FIRST states, causal branch reconstruction and diagnostic counterfactuals
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.qp_branch_audit --out results/kuka_compute_audit_20261119/NEW_first_replay

# Current-code2× pair: same source/config/floorNone, only speed acceptance differs
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.qp_audit_experiments --source results/stage10_stress_20261119/model_axes/speed_repro_v1/speed_2x_p0 --out results/kuka_compute_audit_20261119/NEW_speed2_on --policy old-enabled --track-s .6
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.qp_audit_experiments --source results/stage10_stress_20261119/model_axes/speed_repro_v1/speed_2x_p0 --out results/kuka_compute_audit_20261119/NEW_speed2_off --policy disabled --track-s .6

# Repeat each command withsource speed_1.5x_p0 andnewoutput for1.5×control.
# Append --no-profile for an otherwise identical uninstrumented component.

# Current gravity-settled active/near-H-guard profiling component
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.qp_audit_experiments --kind stage13 --source results/stage13_site_direction_20261119/runs/S5_D1 --out results/kuka_compute_audit_20261119/NEW_stage13_profile --policy disabled

# Recover full failed native tail before returned-certificate truncation
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.qp_rejected_tail_replay --source results/kuka_compute_audit_20261119/checkpoint2/ab/speed2_off --out results/kuka_compute_audit_20261119/NEW_rejected_tail
# Repeat for speed2_on_v2.

# Plot only already saved data; no new simulation
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.qp_audit_plots --out results/kuka_compute_audit_20261119/NEW_plots --timing results/kuka_compute_audit_20261119/checkpoint2/profile_stage13_active

/Users/carl/code/contactPassivity/.venv/bin/python -m pytest -q tests/test_tcp_speed_policy.py tests/test_runtime_audit.py
/Users/carl/code/contactPassivity/.venv/bin/python -m pytest -q
```

The frozen historical128-file speed2× package/driver is preserved at
`results/kuka_compute_audit_20261119/checkpoint2/branch_audit/frozen_speed/`.
Its source hashes and exact driver command are in frozen_sources.json and
the adjacent replay source. Use the canonical copied`kuka_table_sim`package
for historical execution; do not import current modules into that reproduction.
`frozen_speed2x_replay/capture_summary.json` records53native-array byte parity.

The branch helper requires the archived FIRST index in checkpoint1/checkpoint.json
and the accepted Stage10/11/12/13 local source artifacts. These are local-evidence
replays, not a claim that a clean remote clone contains all archived binary logs.
Native model/source hashes are checked before state restoration. Counterfactual
row/bound deletions are diagnostic only; operational policy remains unchanged
except the explicit optional TCP-speed gate.

`checkpoint2/executed_source_pool/index.json` preserves recorded exact hashes
and source bytes for measured controller/tracer/driver versions. Driver-only
label revisions were reconstructed only when bytes match the recorded SHA256.
The index explicitly lists two unavailable nonbaseline files: an unimported
old plotting-only version in the uninstrumented control, and the excluded
invalid profiler prototype. No measured controller dependency is missing.
