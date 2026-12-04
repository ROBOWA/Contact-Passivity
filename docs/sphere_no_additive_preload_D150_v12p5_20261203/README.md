# Opt-in removal of additive normal preload: two paired cold runs

The original baseline is the original finite velocity-feedback controller **plus additive2 N preload**, not an ideal velocity servo. Both new runs explicitly pass `--drop-additive-preload`. The option defaults to false in the owned entry/module, and all inherited controller/runtime/default files remain unchanged.

Original: `Fn_down=Dn*(v_delta-delta_dot)+(1-an)*psi*2+an*Fhat`.
Opt-in: `Fn_down=Dn*(v_delta-delta_dot)+an*Fhat`.

Only the additive term is removed, on approach, contact and reacquisition. Ftouch=2 N still defines initial inverse depth2/khat, reference2→10 N, and the original handover comparison. Dn=Dt=150 Ns/m, penetration80/s, radial6/s, model damping40 Ns/m,50% measured-drag FF, gates/rho, beta/mu, rate/depth limits, orientation/posture, actual joint amplitude/slew limits and sampling remain unchanged. Plant is explicit tool-only spherical KV38,000 N/m and40 Ns/m, friction0.15, sphere radius1 m, contact-circle radius80 mm, target12.5 mm/s. No QP/tank/human force or hardware.

## Execution and provenance

The actual physical trajectories are in `results/track-compliance/outputs/sphere_no_additive_preload_D150_v12p5_20261203/attempt02/`:

- `revised50_khat38000_nopreload_500_1000`
- `revised50_khat47500_nopreload_500_1000`

Actual source: `091551c7fb3648c7a2cf77cda1652250e9d09ffa`; parent PID10253, start Thu Dec3 21:31:40 2026, OS exit0. Each integrates60,000 native1 ms steps, with30,000 synchronous DS/impedance/torque updates and29,999 causal estimator commits. Complete robot/sensor/noise initial JSON matches its retained original run exactly. Compiled physical properties match between the two new constructions. Source references are the old D150 run `3ae4817` and controller-only stiffness run `ad7b028`; neither was rerun.

`attempt01` is retained as an implementation failure at source `c7028a7`: a missing hashlib import stopped both constructions before noise identity/any native step. Each has0 integrated steps,0 DS and0 tau updates. Original code/tracebacks/configs/summaries remain available, with historical source recoverable at that commit. The only runtime fix was the import; a new static global-dependency regression passed. The original planned two physical conditions were then executed in the separate attempt02 directory, without tuning or any physical retry. Thus there were four robot constructions in total, two of which never integrated, and exactly two new physical trajectories.

Three focused option/default/state tests and the additional dependency regression pass with real model/data/integration tripwires at zero. `RUN_LOOP_DELTA.patch` documents the inherited physical run loop and added constructor/logging bindings.

## Native paired results

Every steady score uses all50,000 native START samples in[10,60), force error against the common10 N task target and signed along-circle speed error against12.5 mm/s, including weak-contact samples. Loaded radius/sweep retain the earlier physical predicate(gap<0 and trueFn>0), which is **not** proof of10 N loading.

| khat N/m; additive preload | First touch s | Actual inward speed / held vDS at touch mm/s | First loading peak N@s | Confirmed contact / first10 N reference s |
|---|---:|---:|---:|---:|
|38,000; original|0.892|18.615673 /3.427072|7.788053@0.909|0.932 /3.002|
|38,000; removed|1.400|6.200741 /3.900263|2.368490@1.415|1.796 /3.796|
|47,500; original|0.892|18.592537 /2.587744|7.702799@0.909|0.932 /3.516|
|47,500; removed|1.400|6.114075 /3.075567|2.252492@1.415|Never /Never|

First peak was preregistered as the first native local maximum with at least0.05 N rise in the preceding5 ms and0.05 N drop within the next10 ms, within the first physical contact branch, without smoothing. All four detected peaks qualify and also equal their first-branch maxima. First-touch requested vDS is the actual held controller value, not assumed6 mm/s.

| khat; preload | True Fn mean / RMSE N | FT RMSE N | Mean speed / RMSE mm/s | Loaded radial RMS mm | Net sweep deg |
|---|---:|---:|---:|---:|---:|
|38k; original|10.013361 /0.310987|0.311149|7.768999 /4.952673|0.058340|331.327343|
|38k; removed|10.015914 /0.317498|0.317612|7.777893 /4.943982|0.052815|330.010799|
|47.5k; original|9.898662 /1.373932|1.373962|7.783076 /4.960873|0.046880|330.280531|
|47.5k; removed|0.381603 /9.618460|9.618528|12.126393 /1.417613|0.020958|508.334112|

The removed38k case improves initial impact but does not improve steady force RMSE. Its global force peak is11.368471 N at4.278 s (original11.344886 N at5.660 s), no over15 N, no full circle by60 s. It unloads at1.441 s, geometrically separates at1.442 s and recontacts1.471 s; one loss/reentry. The first40 ms continuous physical contact is1.400→1.440 s; the stricter measured-load controller confirmation occurs later. Steady requested FF mean0.746158 N, enabled100%; slew-limited updates24,120, amplitude-limited0. Original slew count24,403.

The removed47.5k case physically touches but **never passes the controller acquisition gate**, never enables model FF, beta updating or the10 N ramp. Its global force peak remains the initial2.252492 N; it unloads1.438 s, geometrically separates1.439 s, and recontacts1.476 s, then retains weak physical contact. Forty milliseconds of continuous physical contact is confirmed only at1.516 s. Its geometric/weak-contact circle completes at42.914 s, but this is **not a successful10 N wiping lap**. Steady requested tangential FF is zero, despite the unchanged nominal50% setting; slew count16,433, amplitude-limited0. Original47.5k peak16.046671 N at3.787 s and slew count22,758 remain preserved.

## Why the high-model case does not acquire

The gate still requires20 consecutive500 Hz packets with penetration>0 and measured normal force>=0.5 N (40 ms). The new high-model case reaches at most17 packets(34 ms). Its an=rho=0 and beta=0 throughout; Fref remains2 N and delta_c remains2/47,500=0.042105 mm. Actual steady depth averages0.010042 mm and requested vDS2.565034 mm/s, balanced by only0.381603 N of real contact force.

A scalar quasistatic calculation with no model term and no additive preload gives
`Fn≈kp*Dn*kdelta*(2/khat)/(kp+Dn*kdelta)`.
It predicts0.384 N at khat47.5k, close to the native0.381603 N and below the unchanged0.5 N gate. This is an explanatory approximation, not a substituted plant or an ideal velocity experiment. For38k it predicts0.48 N, also near the threshold; this particular trajectory nevertheless obtains20 qualifying transient/noisy packets at1.757–1.795 s(min measured0.500943 N). The true current force at1.796 s is0.483128 N; that does not violate the gate, which consumes the preceding completed, noisy F/T packet. This single paired seed does not establish acquisition robustness for other seeds.

## Implementation checks and export

All60,000 native rows in each new case have additive preload exactly0. Original velocity feedback remains active and force/torque is integrated normally, with no direct q/v assignment after cold initialization. On30,000 recorded control states per case, the unmodified original controller is independently queried/replayed on the same causal input history: every other query field matches exactly; the force-command difference equals the deleted preload term within4.31e-16 N. `SAME_INPUT_CHECKS.json` records this proof. The original measured-load detector, beta/ref/depth updates and scalar limits are unchanged.

`PAIRED_METRICS.json`, `PAIRED_EVENTS.json`, per-case metrics, and `ACQUISITION_DIAGNOSTICS.json` contain original/new data. `READOUT_01.txt` retains two NPLOAD_ROW lines plus NPLOAD_EVENTS. The15 N rule remains observation-only; neither new trajectory exceeds it. Other original protections were active and did not terminate either new trajectory.

`NPLOAD_TRACE.json.gz` is the comparison-figure payload: all four cases have61 actual native points at10 ms offsets −0.10…+0.50 s relative to first touch, plus121 actual native points at50 ms from0…6 s. Values are rounded3 decimals with no interpolation. Requested vDS/Fref/an/modelFF are the held command values at each physical START point. Relative rows include10 ms native force min/max envelopes; exact native event times/peaks are also included. TRACE_META binds gzip/JSON bytes and SHA. Four3500-character-or-smaller NPLB64 parts were emitted through two separate captured shell commands.

Actual command, from `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1 \
 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_normal_preload_option \
 --scenario configs/sphere_no_additive_preload_D150_v12p5_20261203.json --drop-additive-preload \
 --out results/track-compliance/outputs/sphere_no_additive_preload_D150_v12p5_20261203/attempt02
```

The pure closed readout uses `-m kuka_table_sim.sphere_normal_preload_readout --out <same output> --docs docs/sphere_no_additive_preload_D150_v12p5_20261203`. It performs no integration or model construction. Native NPZ remains lossless and local, without redundant binary git copies. No public defaults, old results, unrelated tracks, or user files were changed/deleted.
