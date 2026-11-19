# Final closure reproduction

From the research worktree, use unique NEW output paths and the configured Python.
Do not overwrite accepted prior artifacts. Normal/old-policy experiment invocations
are in CURRENT_ENTRYPOINTS.md.

```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.qp_audit_closure --job A_tool --out results/NEW_A_tool
```

Repeat **serially** with`--job A_middle`,`A_tangent`,`native_rejection`, each
with its own NEW output directory. Each uses the exact archived admitted
physical source/input, currentno-floor/no-TCP-gate policy and explicit legacy
actuator-work accounting. Full2.5s standby Yield is verified; applied finite
fallback/release data are retained. No240ms Track success is assumed.

`--job watchdog`is the separately labelled existing virtual`qp_timeout`fault
on the archived1.5×source. It is never counted as a natural failure rate or
hardware deadline measurement. The natural native-rejection run uses no fault.

The current closure data were built with:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python results/kuka_compute_audit_20261119/closure/build_final.py
/Users/carl/code/contactPassivity/.venv/bin/python results/kuka_compute_audit_20261119/closure/review/validate_closure.py
```

The first command only reads saved data and renders the report figure; it does
not run simulation. The review script independently reads native arrays/spans.
The separately saved native-model diagnostic replays only the rejected four-
substep candidate and is labelled private/not executed on the actual branch.
Sources and exact commands/hashes are indexed by FINAL_ARTIFACTS.json.

Final focused regression command:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m pytest -q tests/test_current_experiment_entrypoints.py tests/test_runtime_audit.py tests/test_tcp_speed_policy.py tests/test_stage12_force_floor.py tests/test_stage13_study.py tests/test_stage5_feasibility.py tests/test_stage5_wrench.py tests/test_stage9_realization.py --disable-warnings --maxfail=1
```

Result:60passed/21.87s. The prior913-test full baseline remains valid; no broad
controller/solver change warranted repeating that long suite.

Earlier controlled speed pairs, frozen128-source2×reproduction and full rejected
tail reconstruction commands remain in REPRODUCE.md. Same-source paid Recover
is not provided by the current direct-wrench owner; do not substitute the legacy
recovery fixture with different rates/margins or reset state/banks to fabricate it.
