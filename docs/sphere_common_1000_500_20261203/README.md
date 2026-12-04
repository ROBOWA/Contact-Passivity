# Common-clock sphere pair: 1000Hz physics / 500Hz DS and impedance

Two new cold60s trajectories completed; each60000 mj_step calls,30000 DS and30000 whole-torque updates. Run source a6450f07e368a51df92888d0579b67d467b14ee3, PID5988, parent OSexit0. Four focused pure adapter checks passed. Prior13sourcepins and all historical outputs remain unchanged. New common config changes ONLY schema,native_dt=.001,control_dt=.002; method-resolved intrinsic parameters are inherited.

Each physical interval has exactly ONE mj_step, model.opt.timestep.001; inherited integrator implicitfast, no split step1/step2/substeps/warmup. mj_forward only refreshes current kinematics/dynamics and does not integrate. DS/query, minimal-rotation SLERP reference, impedance,current Jacobian,orientation,posture,bias and complete torque all update at even ticks0,2,...; between them the entire actual torque and all torque components are held. Native logs verify held_tau_mismatch=held_aux_mismatch=0 both. Actual final MuJoCo time59.999999999950866s; max clock residual4.914e-11s. No1ms re-limiting is applied on held steps. Torque slew limits use rate*.002 once per control update, max ratio1+roundoff; physical/finite-state/joint/workspace/collision/solver/storage/wall guards remain. The15N true-force check is record-only in BOTH methods, with no plant-force clipping. Neither new run exceeded15N.

Geometry/plant preserved: tool-only analytic1m sphere,80mm actual contact-circle reference,10mm/s contact-locus speed,KV38000N/m+40Ns/m,mu.15; identical old solvedq at approx7.9986mm local-normal gap,zeroqdot, no new IK trajectory. Common finite2Hz posture/orientation law and local-normal minimal SLERP are unchanged. Amanhoud d150,3N->10N strict FT threshold,original normalized Eq33 field and60J single tank remain; revised d400,2N->10N ramp/normal model/residual/50%measured-drag FF remain, without tank/QP/Brake. The methods retain these intrinsic differences despite identical timing. No old asynchronous run is repeated.

At every1ms START the analytic plant reaction is recomputed from the current actual state and applied with its COM moment. WristFT is measured at that physical START and published at END. At even control tickk the latest legal packet is k-1 (at k0 no fabricated measurement). Both consume this same clock protocol. Amanhoud selects ONE packet per500Hz decision for its ten-sample mean: nominal20ms window, first-last18ms, versus previous200Hz nominal50ms/first-last45ms. Gate and tank recursion are exact against all decisions; tank dt=.002,minimum59.674431427J,output interventions0.

Revised ControlClockDS reuses the frozen class/query/commit and explicitly sets private h=.002. Residual/contact estimation commits one latest synchronized prior packet at the control START, before the query; initial control has no available packet. Thus30000queries/torques and29999estimator commits, without an extra terminal update. Original40/20ms contact counters,2s ramp,beta tau.15s,mu tau.12s/rate4/s,depth-rate.8mm/s and blend durations keep physical seconds. Direct pure replay of EVERY estimator commit matches beta,mu,delta_c,rho,ramp/blend ages and contact counters exactly. Actual sensor contact confirms1.176s and full10Nreference3.176s, exactly2s apart. Valid beta/mu updates29402/28757; air modelFF at query is strictly0. Held outputs between controls are intentionally not recomputed.

Both full initial/sensor/noise records are exactly equal. New noise bank is60000x3 at1ms,seed3122026,sigma.01N/axis,SHA b6c24702a1fafdb260cea912d9139faca24780ed3348e4ccba5593b43c4989bc. This is paired on the NEW grid; no old4kHz hash or time-history identity is asserted.

|quantity|Amanhoud|Revised50|
|---|---:|---:|
|first actual contact s|.426|1.135|
|contact exits/reentries|0/0|0/0|
|loaded fraction|.992900|.981083333|
|true force peak N @s|14.919191949 @.458|11.653818229 @37.610|
|>15N sampled intervals|0|0|
|first500ms force-band enter/confirm END s|.623/1.123|34.914/35.414|
|last500ms force-band enter/confirm/end s|45.151/45.651/60|50.301/50.801/50.806|
|loaded net sweep deg /circle fraction|174.917290743 /.485881363|348.995202407 /.969431118|
|completed360|false|false|
|loaded radius error RMS/maxabs mm|12.510484379/18.724516452|.079198451/.256088757|
|[10,60) trueFn mean/RMSEvs10 N|10.050872225/.227274123|10.025699973/.460655244|
|[10,60)FT mean/RMSEvs10 N|10.050806441/.227448398|10.025638850/.460781340|
|[10,60) signed speed mean/RMSEvs10 mm/s|3.551664852/6.798425045|8.230820035/3.681280631|
|[10,60)orientation mean/RMS/max deg|.048039293/.058938937/.145879442|.098375529/.109937196/.247591646|
|slew-limited controls /30000|23099|28173|
|amplitude clipping controls|0|0|

Each fixed window includes ALL50000actual native samples, including high-error/negative-speed intervals; one trajectory per method, no statistical repeats. Minimum signed speeds are-1.521821025/-4.645926751mm/s. Neither completes360degrees. Revised has smaller radius/speed errors, but larger force/orientation RMS under this timing. Newforce-band entries are temporary; final revisedFn9.202809738N is outside9.5..10.5N. Persistent slew limiting is retained and disclosed, not bypassed or tuned. These observations do not isolate a unique causal mechanism or establish a general method ranking.

Amanhoud first3->10 at.438s,no return. Full events,force-band and all native-derived metrics are in method_METRICS.json; original failures are null. CSV rows use actual contact point p=x-.009n when loaded, sphere projection in air,xy relative(.55,0)inmm; vt=azimuth dot contact-locus derivative, not material slip. contact means gap<0 AND trueFn>0, independent of controller mode. loaded_segment_id0inair/1incontact avoids drawing across the initial gap.

PAIRED_TRACE.csv combines both real traces,1336rows each/2672total: complete0.1s grid UNION0..1.5s every.002s plus actual terminalEND, deduplicated integer native ticks, no interpolation. Terminal Fd is the last actually held reference. TRACE_IDENTITY.json binds raw/zlib hashes. HZHASH/HZX carries this single CSV; no figure or paper rewrite.

Reproduce from this Ccwd, FRESH output only:
```
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_common_hz --config configs/sphere_common_1000_500_20261203.json --out <FRESH_OUTPUT>
```
Closed pure audit:
```
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_common_hz_readout --out <CLOSED_OUTPUT> --docs <FRESH_EXISTING_ANALYSIS_DIR>
```
No new hardware,external messages,other tracks,old-run mutation or parameter tuning.
