# Jointly verified finite Brake-duration candidates

The user subsequently fixed the requested wiping **diameter at 200 mm** and
explicitly authorized a finite choice of durations inside the same joint
quintic Brake family. This document verifies that narrowly scoped change using
the already audited 25 mm-radius rejected successor; it is **not a new 25 mm
full run** or evidence that the 100 mm-radius full demonstration has passed.
The historical 80 ms rejection and all previous artifacts remain preserved.

## Selection contract and runtime coupling

`kuka_table_sim/verified_brake_candidates.py` adds an opt-in bounded choice;
`CommonBrakeRollout`, its legacy 80 ms default, and the fixed piY law are
unchanged. The declared order is **80, 120, 160, 240, 320 ms**. Candidate configs
change **only** `brake_duration_s`; the existing 0.03 rad/s stopped-entry set,
1 ms held-command delay, original requested-torque law, magnitude/slew limits,
15 N contact cap, physical zero bank floors, numerical tolerances and full
fixed-Yield validation all remain effective. The utility validates unique,
positive, fast-step-aligned durations, at most eight, in explicit given order.

`select_common_brake` independently evaluates the complete known-input pending /
Brake / fixed-Yield path for each candidate and returns the first **fully**
feasible result, or no dispatchable result. Both reserves are taken from that
**single chosen realized trajectory**, including prefix zero and actual spill:
`R_i = max(0, max_s(initial_balance_i - actual_balance_i(s)))`.
There is no separate E-versus-H policy choice or bottom clipping. The helper
does not move the live plant, advance a mode/timer/queue, pay a transfer or
commit a command. Defaults remain the one-candidate legacy 80 ms behavior.

A preview does not certify a different subsequent human program. The main owner
must therefore iterate the same bounded configs around **both** reactive-anchor
construction and the final full-prefix-plus-terminal certificate. For each
candidate T, the intended strict-Yield entry is derived from actual prefix end
plus queued/held delay plus **T**, rather than hardcoded `+0.081`. The preview,
reactive anchor and final common rollout all use that **same T**. Only the final
original-plant certificate admits the selected branch, and its actual phase
array and verified boundary times govern runtime dispatch/handoff. Configuration
signatures retain the selected duration and the full pending/input identity.
A later changed input still requires fresh coverage; a scalar reserve is not a
substitute for a valid joint continuation.

## Audited counterexample and actual improvement

Causal source:
`results/stage8_recovery_circle_20261118/backup_diagnostic_1p25_verified`.
The 29.838 s actual state was reconstructed from **68,560 bitwise-matching native
q/v samples**, with zero reconstructed nominal-request error. The ten original
unissued candidate commands are replayed to their original **29.848 s**
successor, with original banks and known spring-hand input. No state is inserted
into the new continuous demonstration.

The 80 ms policy reproduces the exact original stopped-entry failure at
**29.929 s**, joint speed **0.048161449 rad/s**, exceeding **0.030 rad/s**. It
loses table contact for 2.75 ms; the resulting requested torque jump is limited
by unchanged actuator slew. Detailed causal evidence is retained in
`docs/stage8_recovery_circle_20261118/backup_1p25.md`.

A first preliminary probe uses only the three known main pushes, excluding the
additional reactive Yield push. Full 2.5 s piY validation gives:

| Brake duration | Complete known-main path | Stopped-entry max speed | Minimum B_H | Yield positive work |
|---:|---|---:|---:|---:|
| 80 ms | Rejected: stopped-entry test | 0.048161449 rad/s | 1.572096 mJ | Not entered |
| 120 ms | Pass | 0.008877802 rad/s | 1.495065 mJ | 0 J |
| 160 ms | Pass | 0.006204109 rad/s | 1.400771 mJ | 0 J |
| 240 ms | Pass | 0.003274762 rad/s | 1.158896 mJ | 0 J |
| 320 ms | Pass | 0.003286190 rad/s | 0.799124 mJ | 0 J |

A separately documented 480 ms probe is **not** in the selected candidate list:
it fails a genuine human-bank prefix at 30.099500 s, -1.162799 microjoules at the
first violation. Its native fast-step minimum reaches -4.659874 microjoules.
These negative values are retained; longer stops can spend more human work.
No duration is made admissible by raising a cap or relaxing a floor.

The decisive regression then regenerates the **full reactive hand program** for
each duration, including the unchanged later upward spring-damper push, and
runs the original joint certificate through all ten candidate commands, held
delay, Brake and 2.5 s of the exact same fixed piY. The 80 ms preview fails;
**120 ms preview and full certificate pass**:

| Quantity | Full reactive-program certificate |
|---|---:|
| Strict fixed-Yield entry / finite horizon end | 29.969 / 32.469 s |
| Stopped-entry largest actual joint speed | 0.008877802 rad/s |
| Minimum b_E / B_H | 1.610308631 / 0.001495064871 J |
| Native / endpoint force peaks | 6.748299119 / 6.747034161 N |
| Largest positive sampled Yield p_H | 1.28008e-10 W (tolerance 1e-7 W) |
| Integral of positive Yield p_H | 6.83195e-13 J |
| Whole prefix+terminal paired R_E / R_H | 0.082915208 / 0.000211536411 J |
| Terminal-origin paired R_E / R_H | 0.086481446 / 0.000185996489 J |
| Largest ledger closure residual | 8.88e-16 J |
| Native samples | 10,524 |
| Wall time for full component study | 5.08 s |

The reactive secondary starts at 31.199 s and ends at 31.949 s, computed using
the selected entry while preserving its original amplitude/ramp/duration and
current known-point construction. Both reserves refer to the same accepted
trajectory; differing reserve origins explain why terminal-origin E reserve can
exceed the whole-prefix-origin E reserve after regenerative earlier work.
The supplied source snapshot remains unchanged. This is finite deterministic
native-sample evidence, without a uniform envelope, realtime or hardware claim.

## Commands, tests and files

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m pytest tests/test_verified_brake_candidates.py tests/test_common_brake.py -q
$PY -m kuka_table_sim.stage8_brake_candidate_study --out results/NEW_brake_candidate_regression
```

Focused tests: **27 passed in 10.51 s**. They cover bit-identical default versus
legacy commands/balances/paired reserves, unchanged configuration coefficients,
explicit two-step pending prefix with a 120 ms policy, exact shared first piY
command, and a zero-human-budget case where every candidate fails with its
negative prefix retained and no returned dispatchable commands.

Actual local evidence:

- `results/stage8_200mm_20261118/brake_candidates/duration_probe_known_main_only.json`
- `results/stage8_200mm_20261118/brake_candidates/full_reactive_certificate/summary.json`
- `full_program_trials.json`, `known_main_only_selection.json`,
  `selected_certificate_native_trace.npz`, `selected_certificate_commands.npz`,
  `selected_force_program.json`, `selected_brake_config.json` in that directory.
- Compact committed evidence in `evidence/brake_candidate_full_program.json` and
  `evidence/brake_duration_probe_main_only.json` next to this document.


## Actual integrated cache regression

After integration, the **actual** `ContinuationCache.build` is independently
called on that same 29.838 s source and ten-command prefix, configured with the
five declared durations. It selects 120 ms, retains the first 80 ms stopped-entry
failure, and produces the same final reactive-program certificate and exact
metrics above. The source controller, physical state, banks, observer rows,
step counters and payment object remain unchanged. A repeated exact cache call
returns the same proof object rather than recomputing or using stale scalars.

`tests/test_stage8_brake_cache_regression.py` passes **1 test in 3.67 s**, using
an approximately 10 KB trusted local simulation fixture under
`tests/fixtures/stage8_brake_candidates/` with exact source/hash provenance.
It checks the actual first rejection, selected duration and 120 Brake phases,
1 held step, 2,500 Yield steps, stopped entry, signed prefix reserves, both floors,
force, ledger closure, source immutability and exact-signature cache reuse.
This is a short component replay; it does not rerun the full 25 mm demo.

```sh
$PY -m pytest tests/test_stage8_brake_cache_regression.py -q
```

Small output metadata:
`results/stage8_200mm_20261118/brake_candidates/actual_cache_regression.json`.
