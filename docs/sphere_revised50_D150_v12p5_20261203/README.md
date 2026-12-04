# Sphere 12.5 mm/s: matched translational D=150 Ns/m

Exactly one missing cold Revised50 condition was executed. It completed 60 s, 60,000 `mj_step` calls at 1 ms, 30,000 synchronous DS/impedance/torque updates at 2 ms, and 29,999 causal estimator commits. PID 8344, start Thu Dec 3 20:16:57 2026, observed OS exit 0. No physical retry or protection stop occurred. Original Amanhoud D150, Amanhoud+mirror50 D150, and Revised50 D400 were reused from their verified closed metrics; none was rerun.

Run source: `3ae48174f776ee16950559814a1f10593ab9da28`; unchanged common-rate runtime: `a6450f07e368a51df92888d0579b67d467b14ee3`. The new wrapper calls the original `sphere_common_hz.run_case` once through its non-author branch. All 16 inherited source/config/model pins are exact. No published defaults or historical outputs changed.

## Gain identity

New independent config: `configs/sphere_revised50_D150_v12p5_20261203.json`, SHA256 `4d48b956742b7b4b1ad9e978574c2993ea40b4eb6763c4339ebfa362764fafb0`.

Relative to the original Revised50 resolved configuration, only `d_normal_Ns_m` and `d_tangent_Ns_m` change 400→150, plus the bookkeeping method label. Intrinsic radial=6/s, penetration=80/s, target 12.5 mm/s and 10 N, 50% measured-drag FF, model/estimator/gates/ramp/depth and velocity limits, sphere/robot/initial state, noise seed/bank, orientation, actuator amplitude/slew limits and all physical guards remain unchanged. Full initial robot/sensor/noise JSON is identical. The sphere is still analytic tool-only KV, radius 1 m, 80 mm horizontal material-contact circle, stiffness 38,000 N/m, damping 40 Ns/m, friction 0.15. No human force, QP or Brake is active. The 15 N rule remains observation-only for all conditions.

Actual executed branches use `parallel=held['Fparallel']` and `inward=held['Fn_inward']` (`sphere_common_hz.py:77`). Query uses `d_normal_Ns_m*(v_delta-delta_dot)+preload_ff+model_ff` (`sphere_wiping.py:134`) and `d_tangent_Ns_m*(psi*v_wipe-v_T)+Fff` (`sphere_wiping.py:143`). On all 30,000 native control records, direct inversion recovers normal D=150 within 7.6e-9 Ns/m and tangent D=150 within 1.2e-13 Ns/m. Force-command reconstruction errors are below 9e-16 N. This verifies effective branch values, beyond merely reading the config. Both held torque and held auxiliary mismatches are zero; actual MuJoCo end time differs from 60 s by only 4.9e-11 s.

## Same-D comparison

Every steady statistic uses all 50,000 native START samples in [10,60); speed error is against 12.5 mm/s, force error against 10 N. Loaded radius RMS uses all actual contacting material-point samples; signed sweep uses only native intervals loaded at both endpoints, retaining reversals and never joining gaps.

| Method, D=150 Ns/m | Mean speed / RMSE mm/s | True Fn mean / std / RMSE N | FT RMSE N | Loaded radius RMS mm | Net sweep deg | First circle END s |
|---|---:|---:|---:|---:|---:|---:|
| Original Amanhoud, reused | 4.441290 / 8.228077 | 9.978091 / 0.159593 / 0.161090 | 0.161468 | 8.649162 | 210.505799 | Not completed |
| Amanhoud+mirror50, reused | 7.733748 / 4.987159 | 9.994899 / 0.109270 / 0.109389 | 0.109808 | 0.517918 | 326.096057 | Not completed |
| Revised50 D150, new | 7.768999 / 4.952673 | 10.013361 / 0.310700 / 0.310987 | 0.311149 | 0.058340 | 331.327343 | Not completed |

## Revised50 gain-only pair

| D Ns/m | Mean speed / RMSE mm/s | Fn RMSE N | Loaded radius RMS mm | Net sweep deg | First circle END s |
|---|---:|---:|---:|---:|---:|
| 400, existing | 10.522159 / 3.891283 | 0.465722 | 0.055822 | 445.677069 | 48.856 |
| 150, new | 7.768999 / 4.952673 | 0.310987 | 0.058340 | 331.327343 | Not completed |

The new run first touches at 0.892 s, exits at 0.937 s and recontacts at 0.960 s (23 ms physical loss); no subsequent loss. Whole-run contact fraction is 98.475%. First controller contact confirmation is 0.932 s and first full 10 N command is 3.002 s. Peak actual force is 11.344886 N at 5.660 s, never exceeding 15 N. Its first 10±0.5 N/0.5 s band starts 14.075 s and confirms at END14.575 s; the last qualifying continuous band ends54.002 s. Endpoint force is 10.633044 N, so permanent settling is not claimed. Steady force range is9.002877–11.043954 N, signed speed4.504073–10.824638 mm/s.

New slew-limited updates:24,403/30,000 (Amanhoud:22,203; mirror50:24,532; Revised400:27,006). No amplitude limiting. Actual max torque69.116077 Nm on J2; max amplitude-limit fraction0.215988. Other recorded protection margins remain positive. Steady requested FF mean0.745974 N, range0.661760–0.825224 N, enabled100%; whole-run enabled97.04%. It is surface tangent at control dispatch to4.93e-17 N. Requested FF is before total joint limits, not a separately identified post-limit endpoint force.

Matching D does not match the intrinsic DS fields: the Amanhoud normalized radial field and normal force bias still differ from Revised50's6/s radial and80/s depth field. The original Amanhoud tank remains part of that method; mirror FF is outside that original tank; Revised50 has no tank. The D-only pair isolates the two configured D coefficients, but changing D also changes the force produced by the unchanged position-dependent velocity fields. Each condition is one paired-seed trajectory, not independent repetitions. At matched D, mean speeds of the two FF methods are close while their force RMSEs remain different; these data alone do not identify the cause.

## Reproduction and files

Worktree: `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`.

New raw output: `results/track-compliance/outputs/sphere_revised50_D150_v12p5_20261203/attempt01/revised50_D150_500_1000/`.

Already executed command (the runner rejects existing output):

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1 \
 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_revised50_gain150 \
 --config configs/sphere_revised50_D150_v12p5_20261203.json \
 --reference /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_common_1000_500_v12p5_20261203/attempt01 \
 --out /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_revised50_D150_v12p5_20261203/attempt01
```

Pure closed analysis uses `-m kuka_table_sim.sphere_revised50_gain_readout --out <same out> --reference <same reference> --docs docs/sphere_revised50_D150_v12p5_20261203`. `READOUT_01.txt` preserves the first analysis-only path-normalization error; after resolving CLI paths, `_02` completed successfully and contains the single GAINROW. No physics or controller was changed or rerun for that reporting fix. `GAIN_BINDING.json`, `CONFIG_DIFF.json`, `METRICS.json`, `GAIN150_THREE_WAY.json`, `REVISED_D400_VS_D150.json`, and `INHERITED_REFERENCES.json` give compact evidence. `MANIFEST.json` binds all new files, including raw native chunks by SHA/bytes; binaries remain local and are not duplicated in git.
