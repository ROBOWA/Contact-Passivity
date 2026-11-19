# Stage10 finite direct-force, direction, material-point and headroom evidence

Base: accepted Stage9 `3d38cc1`. The original constant10N/200mm demo and its
artifacts are unchanged. This is a separate deterministic simulation study.
Each case admits its declared initial balances before execution; none resets
an account during a run. Normal fixtures use bE=3J, BH=8mJ, upper capacities
8J/8mJ, zero physical lower floors, zero dissipation credits and the original
15N cap, Track6N force floor, actuator/slew/workspace and joint limits.

Sources are actual controlled HOME-to-circle snapshots at23.180s and30.680s
(last-computed reference phases2.925870 and4.496666rad), with exact radius100mm,
period30s and force amplitude0. Complete controller/integration state and an
exact compiled plant are saved and hash checked. Source warm-up measurement
ledgers are not mission funding: each independent fixture explicitly admits
its own budget and verifies a joint continuation before dispatch.

## Coverage and measured outcomes

The sparse46-cell grid tests four material points: tool/EE (`sphere_tool`,
local0,0,.137m), forearm (`link5`,0,.04,.12), intermediate (`link3`,0,.045,.2155)
and proximal (`link2`,0,.025,.10). All six world directions are tested at the
forearm; cross-site matched vectors are+Y,-Y,+X. Declared magnitudes include
.2,2,5,8,12,16,32N and two100/500N normal-overload cases. Phase1 samples are
selected+Y cross-site cases. This is not a complete Cartesian grid or uniform
force envelope. The actual time-varying force and reached peak are logged;
a halted100/500N requested pulse need not reach its declared peak.

Every screen runs original native, unfiltered nominal dynamics until240ms or
its first violating native prefix. Its separate hypothetical Brake/fixed-Yield
backup starts at100ms or the last earlier valid fast boundary. That backup is
not applied to the nominal screen. Native results:35 both complete/backup
feasible;4 nominal complete/backup rejected;5 nominal failures with an earlier
feasible backup;2 both fail. All native footprint audits remain inside the
finite table, minimum42.087mm over these short sampled screens.

The initial18-case actual-supervisor subset contains134,536 native samples:

| Actual result | Cases |
|---|---:|
| Completes requested Track horizon |4|
| Candidate failure, verified stored fallback applied |7|
| Genuine raw H guard ->Brake/Yield |1|
| Genuine raw E guard ->permanent TerminalYield |4|
| Initial known-input common continuation unverifiable, zero dispatched samples |2|

All dispatched native constraints/accounts pass the independent reader.
Actual minima are bE14.990mJ and BH1.149mJ across admitted samples; native force
ranges0..11.0053N including reference-free Brake/Yield. Track force floors and
endpoint force caps are checked separately. Zero-force Yield is not a10N
tracking error. No recovery or paid transfer is tested in these short direct
fixtures; the accepted Stage9 study supplies that separate evidence.

The weak.2N forearm input completes240ms Track with15 actual QP ticks above
.01Nm, peak.123642Nm and minimum BH7.5395mJ. Force RMS is.008350N and path RMS
.125952mm. Nominal force RMS is.004410N/path RMS.111723mm. These are actual
Track metrics, not rejected-proposal metrics or pose-deflection ablations.
The+Y unit generalized-force norms are.6736(tool),.4638(forearm),.1574(link3)
and.0148(link2)Nm/N; the velocity/work sign differs across material points.
No claim of superior proximal compliant motion follows from these norms.

## Negative results and source of rejection

The matched2N forearm nominal screen is viable for240ms: Fn9.9876..10.0306N,
minimum BH3.8661mJ and an earlier feasible backup. The applied QP instead
rejects its own UNISSUED future candidate at23.208s because the original-model
endpoint force would reach15.2483N. It dispatches a valid stored continuation
at23.200s before those proposed actions. This is a task-robustness limitation
of the tested local model/soft-row/optimization path, not a proof that2N is
physically impossible or an applied cap violation.

Other representative applied categories remain separate:

* Assist/tool/intermediate2N cases: genuine sampled hard affine infeasibility;
  independent LP diagnoses actuator/slew plus physical-geometry conflict.
* Transverse2N: hard LP feasible, production solver postcheck status
  `primal_rejection`; numerical/postcheck failure, not hard infeasibility.
* 5/8N matched applied supplements: full actual force pulses occur during a
  verified fallback; no meaningful QP was applied before anticipatory rejection.
  They are protected responses, not successful Track interactions.
* Raw H/E below-threshold fixtures dispatch guards before QP. Simultaneous
  near-below cases retain E priority. Initial zero BH/large-force refusals are
  explicitly zero-dispatch cases; a robot cannot deny a real external force.

The5N unfiltered nominal screen first crosses BH at23.368750s. At its last
valid fast state, counterfactual hard-LP PhaseI=.01892698 with
`account_prefix`+`actuator_slew` conflict. These matrices are analytical
screen-state diagnostics; no applied QP or universal impossibility is claimed.
The100N and500N tool normal-overload screens first violate the endpoint15N
cap at23.211750/23.206500s. The100N local hard LP is feasible; the500N local
LP conflicts on actuator/slew plus geometry. Finite first violations are kept.

Separately, `archived_BH0_reference` rereads the committed Stage5/6 matrix:
old20mm-radius spring-hand sample at12.000s/phase2.926917, initial BH0,
first outgoing debit1.2572652916805338microJ and first torque gradient exactly
zero. `account_prefix` alone is infeasible, actuator/slew alone feasible.
This is a historical matrix reference, not a newly executed200mm experiment.

## Fixed task-frame direction supplement

`direction_supplement/` adds seven2N screens at the SAMEphase0source:
±task tangent,±in-plane radial,±normal, and45degrees(-tangent+radial)/sqrt2.
The phase is2.925869958rad; tangent=(-.214053,-.976822,0),
radial=(-.976822,.214053,0),normal=(0,0,1). These are fixed WORLDvectors
frozen at that saved last-computed reference phase, not rotating force laws.
Actual force and material-point velocity projections onto that basis are saved.
All seven native open screens and their separate hypothetical backups pass.

Four separate actual fixtures retain the same onset/ramp/hold/release settings:

| Fixed direction / actual magnitude | Actual result | QP ticks>.01Nm | BH minimum [mJ] | Force RMS [N] |
|---|---|---:|---:|---:|
|45degree oblique / .2N |240ms Track complete |0|7.7381|.006885|
|45degree oblique /2N |240ms Track complete |161|7.1440|.309444|
|+tangent /2N |verified candidate-failure fallback |21|8.0000|.083093|
|+radial /2N |240ms Track complete |33|8.0000|.289096|

The2N oblique case has peak applied correction.6Nm and path RMS.229211mm.
This demonstrates actual QP action with substantial remaining human budget;
it does not prove a3mm causal pose deflection without a matched shadow.
Positive radial/tangential inputs can recharge BH; no active-budget-benefit
claim follows from merely applying an assisting force.

Combined Ccoverage is53screens plus22actual fixtures/148,860native samples:
7Track completions,8protected candidate-failure fallbacks,5raw guard responses,
2unsupported zero-dispatch starts. All dispatched native checks and the extended
independent point/power/settlement audit pass. Direction geometry tests4/4pass;
this supplement takes200.07s offline, and the extended read-only audit2.07s.
The original world-vector grid and its negative evidence are retained.

```sh
$PY -m kuka_table_sim.stage10_direction_supplement --sources results/stage10_stress_20261119/force_axes/sources/sources.json --out results/NEW_stage10_task_directions
$PY -m pytest -q tests/test_stage10_directions.py
```

## Verification, artifacts and reproduction

The extended independent saved-log reader re-settles all148,860 native samples exactly;
reconstructs body-fixed points and JH*qdot from saved q/qdot with zero observed
position/velocity error; and cross-checks point power against the independent
native generalized-force power to1.11e-16W maximum. No dynamics are rerun by
this audit. Caps, Track floors, Yield positive power and zero credits pass.
The fixed Yield law and empirical margins are unchanged; finite native nodes
provide no uniform/intersample/continuous, uncertainty, hardware or realtime
claim. Native contact dissipation is not certified or credited.

Full local evidence is under
`results/stage10_stress_20261119/force_axes/`:
`grid_v1/`, `applied_5_8N/`, `archived_BH0_reference/`,
`applied_compact_with_directions.json`, `independent_audit_with_directions.json`, and `focused_tests.log`.
The compact copied tables/figures are in `evidence/`. Raw tapes and compiled
models stay local rather than being copied into the document package.
`grid_v1/executed_sources/` freezes the exact grid execution sources. Later
core additions are optional one-tick noise admission and metadata fields;
the force-grid cases have no such noise option. The final-source interface
regressions and saved-log audit are recorded separately.

```sh
cd /Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118
PY=/Users/carl/code/contactPassivity/.venv/bin/python
caffeinate -i $PY -m kuka_table_sim.stage10_force_axes --sources results/stage10_stress_20261119/force_axes/sources/sources.json --out results/NEW_stage10_force_grid
caffeinate -i $PY -m kuka_table_sim.stage10_force_supplement --sources results/stage10_stress_20261119/force_axes/sources/sources.json --out results/NEW_stage10_force_5_8
$PY -m kuka_table_sim.stage10_hard_reference --out results/NEW_stage10_BH0_reference
$PY -m kuka_table_sim.stage10_force_audit --root results/stage10_stress_20261119/force_axes --out results/NEW_stage10_force_audit.json
$PY -m pytest -q tests/test_stage10_stress_core.py tests/test_stage10_hard_reference.py tests/test_stage5_wrench.py tests/test_stage9_realization.py
```

Focused and reused-interface regressions:37 passed in107.61s. Main grid plus
actual subset wall time403.52s with cached sources;5/8N supplement40.51s;
read-only independent audit2.09s. These are measured offline costs, not deadlines.
