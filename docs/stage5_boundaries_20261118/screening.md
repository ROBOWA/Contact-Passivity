# Stage 5 direct-wrench screening

This note covers **62 original-native unfiltered nominal screens and separate hypothetical backups**, not 62 applied-supervisor acceptances. The retained applied subset is a different artifact set: `results/stage5_boundaries_20261118/applied/` (18 cases) plus `applied_supplemental/` (6 additional cases). Their summaries report 20 finite passes and four pre-input initial-backup halts; the failures are retained.

## Configuration and coverage

The accepted Stage 4B parameters are unchanged: bE0=3 J, Emin=1 J, BH0=0.0042 J, Ec cap=4 J, BH cap=0.006 J; etaE=0.015 J, etaH=0.00115 J, lambdaE=200/s, lambdaH=(4,4)/s, gammaE=5 J/s and gammaH=1e-5 J/s. Each independent fixture declares these initial accounts at its saved physical sample; no account is reset during a row. Source snapshots contain complete native integration/controller state at 12 s and 15 s, half a nominal circular turn apart. Original plant solref is 0.020; the calibrated predictor uses 0.021 in the applied comparisons. Screening itself uses original-model truth, not the mismatched predictor.

Three body-fixed material points are used: tool TCP=`sphere_tool` local `(0,0,0.137)` m; forearm=`link5` `(0,0.04,0.12)` m; intermediate=`link3` `(0,0.045,0.2155)` m. The 54 matched world-frame rows use exactly +Y, -Y and +X, magnitudes 0.02/0.2/2 N, all sites and both phases. Six additional forearm rows exercise rotating body-frame directions; two overload rows prescribe tool force in world -Z with 100/500 N requested peaks. These body-frame rows are not substituted into the matched world-vector comparison.

The direct force starts at g=0, ramps smoothly over 50 ms, holds 100 ms and releases over 50 ms. Native sampling is 0.25 ms; the unfiltered nominal prefix stops at 200 ms or its first violating native prefix. A separate backup starts at 100 ms, or the last earlier valid full-fast boundary, and includes held-command delay, 80 ms actual-dynamics Brake and up to 2.5 s fixed Yield. A failed/truncated backup reserve is never certified. No QP/supervisor is applied in these screen rows.

Outgoing human power is pH=-fH·vH and its direct-wrench derivative is dpH=-fdot·vH-fH·aH: **no spring/damper D-hand term**. For body-frame directions, fdot includes omega_world cross fH. The point Jacobian and independently applied generalized-force power agree to 2.78e-17 W. Independent same-quadrature account resettlement error is exactly zero; maximum whole-prefix ledger closure is 1.51e-14 J. Task dissipation credit remains zero.

## Results and matched site comparison

The 62 rows finished in 44.5983 s using two independent worker processes: **56 complete nominal prefixes, six actual first-native violations, and 40 feasible hypothetical backups**. Six violations comprise four human-account crossings at 2 N and two tool-force overloads. The 22 invalid backups comprise 18 positive-Yield-power, two physical-limit and two human-floor failures. A successful nominal prefix therefore does not establish an admissible Yield continuation.

For the following table, every site receives bit-identical **world +Y, 0.2 N** force arrays from the same phase-specific initial q/v/controller state. Work is signed outgoing human work over the common first 100 ms; negative means net human input/recharge. R_H and margin refer only to the independent, feasible backup beginning at that exact 100 ms checkpoint. Initial port projections and subsequent work differ by site; EE motion cannot classify the other material points.

| Source | Site | W_H at 100 ms (uJ) | BH at checkpoint (mJ) | certified R_H (uJ) | BH-R_H (mJ) | backup |
|---|---|---:|---:|---:|---:|---|
| 12 s | tool_tcp | 325.728 | 3.874272 | 229.525 | 3.644747 | pass |
| 12 s | forearm | 238.589 | 3.961411 | 125.060 | 3.836352 | pass |
| 12 s | intermediate | -25.228 | 4.225228 | — | uncertified | positive Yield pH |
| 15 s | tool_tcp | -334.132 | 4.534132 | — | uncertified | positive Yield pH |
| 15 s | forearm | -247.439 | 4.447439 | — | uncertified | positive Yield pH |
| 15 s | intermediate | -17.567 | 4.217567 | 0.000 | 4.217567 | pass |

In particular, the intermediate point charges BH under +Y at both sampled phases while the tool and forearm reverse net work sign at the half-turn. Budget headroom alone does not guarantee nonpositive Yield power: several charged cases still fail the strict fixed-law port-power check. The weak intermediate world -Y, 0.02 N case also has a separately checked **initial g0** backup (R_E=0.018112217688 J, R_H=9.74521835e-8 J, positive Yield pH=0); this is additional evidence, not replacement of a failed direction/magnitude.

## Overload causality

| requested profile peak | first native endpoint (relative) | last integrated force peak | endpoint task Fn | first constraint |
|---:|---:|---:|---:|---|
| 100 N | 11.75 ms | 8.355566 N | 15.246073 N | force_endpoint_upper_N |
| 500 N | 6.50 ms | 8.026123 N | 15.389115 N | force_endpoint_upper_N |

The downwards tool input increases compression from approximately 10.056 N until the 15 N bound fails. These are original-model force evaluations at the **realized native endpoint**, before any hypothetical backup is considered. Each open run stops at that first resolved violation; the requested 100/500 N peaks are consequently never reached. This is not a claim that those peak forces were sustained, nor a failure inferred only from a backup. Exact first-state timestamps, achieved forces, impulse and raw prefix arrays remain in each case folder.

## Prediction versus realized work/reserve checks

A hypothetical backup was not executed on the nominal screen trajectory. Its R must not be compared with later unfiltered work as if both followed the same commands. The meaningful matched comparison available in the applied subset is calibrated-predictor versus original-native **one-fast-step prefix debit** at the same sampled state, followed by original-verifier versus actually committed native debit. Prefix debit includes signed work and spill; it is not a full-mission forecast.

All three rows below start from the identical native/account snapshot SHA `070ae06423c8d8ba4c6fbb644d8954a81dde9dfa85a8972ff1729469ea100e6f`. Reserves and initial BH margin are for that state's immediate common backup. The weak intermediate has a different declared amplitude/direction, so it is not a matched 0.2 N site ablation.

| applied case | amplitude | initial R_E (J) | initial R_H (uJ) | initial BH-R_H (mJ) | max predictor/native prefix error (uJ) | verifier/actual error (J) |
|---|---:|---:|---:|---:|---:|---:|
| same_world_tool | 0.2 N | 0.019773615 | 130.831 | 4.069169 | 0.896 | 0 |
| medium_opposing_forearm | 0.2 N | 0.018503175 | 52.901 | 4.147099 | 0.898 | 0 |
| weak_intermediate_minusY | 0.02 N | 0.018112218 | 0.097 | 4.199903 | 0.895 | 0 |

These are empirical sampled errors, not a uniform mismatch bound. Reserves are refreshed at each admitted successor. For example, `medium_opposing_forearm` later switches to its stored valid backup after a proposed successor fails the 0.03 rad/s Brake-entry membership condition; it is not a raw human-guard event. Its eventual net human work must not be presented as an error against the initial immediate-Brake reserve. Applied minima, guard packet age and actual geometric/force/slew margins are in each case's `summary.json` and `ticks.json`.

## Exact reproduction and provenance

Executed from the continuing KUKA worktree:

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m pytest -q tests/test_stage5_wrench.py tests/test_stage5_screen.py -x
# 13 passed in 4.35s
$PY -m kuka_table_sim.stage5_screen --out results/stage5-direct-screen-probe-20261118 --probe --workers 1
$PY -m kuka_table_sim.stage5_screen --out results/stage5-direct-screen-grid-20261118 --workers 2 --source-cache results/stage5-direct-screen-probe-20261118/sources
```

Use fresh output names for a rerun: existing evidence directories are refused. Include the tiny `stage5-direct-screen-probe-20261118/sources/` cache with the grid. Stable row IDs permit `--case-ids p0_intermediate_minusY_world_0.02N` for an independent selected reproduction.

Artifacts: `results/stage5-direct-screen-grid-20261118/{screen.csv,summary.json,audit.json,validation.txt}`, per-row `open_trace.npz`, `backup_source.npz`, `backup_accounts.npz`, summaries and hashes. `initial_backup_candidates.json` retains the separately labeled initial probes. No accepted source was changed and no commit existed for this increment at execution time: accepted base was `e2cce534871ed9eff351373757255886e32cd224`; exact executed new source is identified by SHA256:

- `stage5_wrench.py`: `563c44427aa5f974c4ff3359be879873be71dc49ed49e16337e8b5cb51914617`
- `stage5_screen.py`: `fa02bb2504d43e089a627eefa614681538ff6214301bae26e55bead0659b2b75`
- Grid `audit.json`: `004e8baa04af8fb531e780400bceb8e7e1169e22af6c7176015855342f65ab86`

These are finite deterministic tests. They establish neither a uniform envelope nor arbitrary-user/indefinite Yield protection, continuous invariance, hardware safety or realtime execution.
