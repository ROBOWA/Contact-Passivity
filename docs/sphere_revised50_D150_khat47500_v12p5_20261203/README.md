# Controller-only khat +25% on the unchanged physical sphere

One new 60 s cold run completed:60,000 physical steps at1 ms,30,000 synchronous DS/impedance/torque updates at2 ms,29,999 estimator commits, zero held-torque/auxiliary mismatches, observed OS exit0. PID8503, start Thu Dec3 20:30:26 2026. Source commit `ad7b0289b6aaee7428e309e5eeeeb879cede316d`. No physical retry or additional trajectory was executed. The baseline is the retained D150 run at `3ae48174f776ee16950559814a1f10593ab9da28`.

Execution completion is not a force-tracking PASS: this new result is substantially worse in normal force, and all over-limit observations remain in the raw data.

## Parameter and physics isolation

The old `km_N_m` key was shared by plant and controller. The new owned `Model47500` deep-copies the controller config and changes only its `km_N_m`38,000→47,500 N/m. The physical config remains38,000 N/m and40 Ns/m. No inherited code or published default is edited. `RUN_LOOP_DELTA.patch` shows the only run-loop changes: private controller construction, read-only property snapshots, and four parameter columns in the native logs.

Actual controller reads all use the private47,500 value: initial `delta_c=2/khat`, query prediction `L=khat*max(delta,0)+40*delta_dot+beta`, query inverse target, completed-measurement beta residual, and commit inverse target/rate-limited depth. `MODEL_READPOINTS.json` identifies the pinned functions/lines. All60,000 native rows record controller47,500/40 and plant38,000/40 exactly. At control instants prediction and inverse-target reconstruction errors are zero; the independent estimator-state replay is exact. D_n=D_t=150, radial6/s, penetration80/s,50% measured-drag FF, speed12.5 mm/s,10 N target, gates, beta parameters/limits, timing and actuator limits are unchanged.

Physical q/v/geometry/F/T/noise initialization is exactly equal to the old run. The controller's derived preload target changes consistently from2/38,000=52.631579 µm to2/47,500=42.105263 µm; other initial controller states retain their original initialization. No trajectory/checkpoint state is restored.

Actual surface contact is still tool-only analytic unilateral local KV:
`Fn=max(0,38000*delta+40*delta_dot)` when delta>0, else0; local friction coefficient0.15. The1 m sphere,80 mm material-contact circle, robot, initial IK solution, seed/noise, posture/orientation, and all other physics are unchanged. All18 inherited source/config/model pins remain exact. No QP, tank or human push is active. The15 N guard is still observation-only; all other original protections remain active.

`PHYSICS_MODEL.json` records the sole constructed model's actual geom properties. Tool and tabletop solref are[0.02,1], solimp[0.9,0.95,0.001,0.5,2]; geom friction is[0.8,0.005,0.0001] for tool and[1,0.005,0.0001] for tabletop. Tool contype/conaffinity remain0/0, disabling automatic tool contact, so these soft-contact values do not define the explicit sphere's38 kN/m. No equivalent MuJoCo stiffness is claimed. Old compiled geom arrays were not archived: old-side evidence is exact XML/runtime/config/library identity plus the original initial/timing records, not a direct comparison against an old compiled-array snapshot.

Legacy `CONFIG.json` in this isolated output retains the physical38,000 key. The authoritative private controller config is `revised50_D150_khat47500_500_1000/CONTROLLER_CONFIG.json`. `CONFIG_BINDINGS.json` and `MODEL_ISOLATION.json` make those roles explicit.

## Actual old/new results

Fixed scoring uses every native START sample in[10,60),50,000 per run, retaining low-load and high-error samples. Speed is actual signed material-contact-point speed along the positive circle tangent, error against12.5 mm/s; force error is against10 N. Loaded radius and signed sweep retain their previous physical-contact definitions and do not bridge air gaps.

| Controller khat N/m (plant38,000 both) | Mean speed / RMSE mm/s | True Fn mean / std / RMSE N | FT RMSE N | Loaded radius RMS mm | Net sweep deg |
|---|---:|---:|---:|---:|---:|
|38,000, existing|7.768999 /4.952673|10.013361 /0.310700 /0.310987|0.311149|0.058340|331.327343|
|47,500, new|7.783076 /4.960873|9.898662 /1.370190 /1.373932|1.373962|0.046880|330.280531|

Neither completes a full circle by60 s. New whole-run true force peaks at16.046671 N at3.787 s (old11.344886 N at5.660 s). There are15 over-15 N episodes:0.373 s of native START samples, or0.388 s of conservative START-or-END intervals. True plant force is never clipped. New steady-window force spans0.518039–16.023951 N and endpoint force is12.523869 N; a persistent10 N settling claim is unsupported.

New first touch is0.892 s, exits at0.937 and1.457 s, recontacts at0.960 and1.475 s. Old run has only the first23 ms loss. New whole-run contact fraction98.445%; no physical loss occurs in the steady scoring window. First full10 N command is3.516 s. First qualifying10±0.5 N/0.5 s band confirms at17.506 s, and the last qualifying band ends51.766 s.

## Depth/model diagnostics, same [10,60) window

| Quantity | Old38,000 | New47,500 |
|---|---:|---:|
|Actual depth mean / std mm|0.263509 /0.008170|0.260491 /0.036047|
|Controller target delta_c mean / std mm|0.263159 /0.00002119|0.262626 /0.003839|
|Beta mean / std N|−0.000023 /0.000805|−2.474741 /0.182348|
|Coincident-control Fn_hat error RMS N|0.000805|0.253255|
|Beta ±6 N saturation|0%|0%|
|Inverse target depth bound saturation|0%|0%|
|Model Fn_hat clipping|0%|0.708%|
|Normal velocity saturation|0%|4.324%|
|Depth-target rate saturation|0%|0%|

The new beta mean is consistent with compensating the extra9,500 N/m times the mean penetration, but dynamic prediction/force errors remain large. This supports static bias compensation on this trajectory, not a causal claim that beta alone caused the oscillations or a general statement about harder physical contact.

New slew limiting22,758/30,000 updates (old24,403), amplitude limiting0, max actual torque69.116077 Nm on J2, actual slew/limit ratio1 within floating precision. Other physical margins remain positive. Steady FF request mean0.725656 N, enabled98.092%, maximum0.984160 N; control-dispatch normal projection<5.34e-17 N. These are requested FF values before total joint limits, not a separately realized endpoint wrench.

## Evidence and reproduction

Run ID/output:
`/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_revised50_D150_khat47500_v12p5_20261203/attempt01/`

Already executed command, from the C worktree (existing output is rejected):

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1 \
 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_controller_stiffness \
 --scenario configs/sphere_revised50_D150_khat47500_v12p5_20261203.json \
 --reference /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_revised50_D150_v12p5_20261203/attempt01 \
 --out /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_revised50_D150_khat47500_v12p5_20261203/attempt01
```

The pure closed-array `sphere_controller_stiffness_readout` uses the same `--out` and `--reference`, plus `--docs docs/sphere_revised50_D150_khat47500_v12p5_20261203`. `READOUT_CORE_DELTA.patch` documents changing only the estimator replay binding while retaining the physical KV checker. `READOUT_01.txt` preserves an analysis-helper method-path error; the copied byte-identical gain helper is rebound to this method in the owned module, and `_02` completes successfully with one STIFFROW. There was no physical retry or runtime correction.

`METRICS.json`, `OLD_VS_NEW.json`, `MODEL_DIAGNOSTICS.json`, `MODEL_ISOLATION.json`, `GAIN_BINDING.json`, `LOGGED_PARAMETER_CHECK.json` and `CLOSURE.json` provide compact audit evidence. Three focused no-model/no-integration tests passed. `MANIFEST.json` binds source/config/report/raw files by SHA/bytes; raw lossless NPZ stays local without binary git duplication. No user files were deleted and no other tracks were modified.
