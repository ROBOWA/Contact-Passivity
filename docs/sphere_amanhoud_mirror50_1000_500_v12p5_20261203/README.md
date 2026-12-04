# Amanhoud sphere + 50% measured-drag FF

Exactly one new 60 s cold simulation completed, OS exit 0, PID 8059, start Thu Dec 3 20:04:07 2026. Run source is `07251be2fb29bbc13cdeac69d25a6c0405f2b8c3`. It made 60,000 calls to `mj_step` at 1 ms and 30,000 synchronous DS/impedance/torque updates at 2 ms, with zero held-torque mismatches. No retry, extra physical trajectory, push, QP or Brake was executed. Full initial state and noise match the existing 12.5 mm/s Amanhoud run exactly. Its resolved config differs only in the method label; all 16 inherited source pins remain unchanged.

New output:
`/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_amanhoud_mirror50_1000_500_v12p5_20261203/attempt01/amanhoud_mirror50_500_1000/`

The existing two reference runs are retained at `results/track-compliance/outputs/sphere_common_1000_500_v12p5_20261203/attempt01/`. Their original compact metrics were reused by SHA, without rerunning them. `INHERITED_REFERENCES.json` records the metrics/native-manifest bindings.

## Only the added wrench changes

`sphere_amanhoud_mirror50.run_case` is the frozen `sphere_common_hz.run_case` with the exact owned changes shown in `RUN_LOOP_DELTA.patch`. The actual original `SphereAmanhoud.decision` still produces the original geometry, normalized direction, 150 Ns/m impedance, strict 3 N F/T-mean threshold to 10 N, and 60 J single-tank output. The shared orientation, posture, bias, Jacobian force mapping, torque amplitude/slew limits and physical guards are unchanged.

An isolated original `ControlClockDS` (the exact sphere Revised50 query/commit) advances its private gate state at 500 Hz using the previous completed physical START wrist-F/T/geometry packet, available 1 ms later. Only its `Fff` is applied. Its normal force, target depth, model feedforward, translational damping and radial velocity commands never replace the baseline commands. Its other internal values are computed solely to retain the original contact/rho handover semantics, and are logged as mirror diagnostics.

The added force is
`Fff = 0.5 * a_T * chi * max(-ell · P_T F_measured, 0) * ell`.
`ell` is the normalized **Revised50** world tangent wiping field: the lifted 12.5 mm/s azimuthal component plus its original 6/s meridian radial correction. That direction is used only for the new FF; the Amanhoud velocity field remains unchanged. The original penetration, measured-load, speed and radial gates, contact/rho blend and forward-motion chi are retained. No Fn_true is passed to this module. Mu is diagnostic, not an FF input.

The new force enters as an additional world tangent **TCP** force through `J_x.T`, summed before the original total joint limits. It is **outside** the original single tank; the original tank still accounts only for its original channels, evaluated along the changed physical trajectory. No passivity claim is made. Requested FF is not claimed to equal a separately realized endpoint force after total torque limiting.

## Results

Scoring uses all 50,000 native START samples in [10,60), retaining every speed/force excursion. Velocity is signed material-contact-point velocity along the positive circle tangent, error against 12.5 mm/s. Force error is against 10 N. Radius RMS and signed sweep use actual loaded material-point geometry; sweep does not bridge air intervals.

| Method | Mean speed / RMSE mm/s | True Fn mean / std / RMSE N | FT RMSE N | Loaded radius RMS mm | Net sweep deg | First full-circle END s |
|---|---:|---:|---:|---:|---:|---:|
| Original Amanhoud, reused | 4.441290 / 8.228077 | 9.978091 / 0.159593 / 0.161090 | 0.161468 | 8.649162 | 210.505799 | Not completed |
| Amanhoud + measured-drag FF, new | 7.733748 / 4.987159 | 9.994899 / 0.109270 / 0.109389 | 0.109808 | 0.517918 | 326.096057 | Not completed |
| Revised50, reused | 10.522159 / 3.891283 | 9.988837 / 0.465588 / 0.465722 | 0.465888 | 0.055822 | 445.677069 | 48.856 |

The new run first touched at 0.410 s and never exited contact; contact fraction is 99.3167%. First 3→10 N switch is 0.422 s, with no return. The cold peak remains 15.007784 N at 0.442 s; native START over-15 duration is 2 ms and START-or-END interval envelope is 3 ms. The existing observation-only policy is preserved, with no clipping of plant force. Revised50's reference peak is 11.464618 N at 32.807 s.

New slew-limited control updates: 24,532/30,000; references 22,203 and 27,006. No amplitude limiting. Max actual joint torque is 68.088846 Nm, and actual slew/limit ratio is 1 within floating precision. All other recorded physical margins remained positive. The original tank minimum is 59.114483 J; both original output multipliers stay 1.

The added FF first became nonzero at 0.450 s. All 450 preceding native rows match the original Amanhoud q, v, Fn, gap, actual torque and noise exactly. Across the full run FF is nonzero on 29,775/30,000 control updates (99.25%), mean requested norm 0.718505 N, maximum 0.844777 N. In [10,60), it is enabled on all 25,000 control updates, mean 0.742581 N, range 0.700891–0.787816 N. Its mean fraction of projected measured drag is 0.499142, including the unchanged chi/gates.

All 52 strictly reverse control updates plus one zero-forward update had zero FF; there is no steady-window reverse case. Loaded reverse behavior is also covered by the synthetic fixture. Control-dispatch `max(abs(Fff·n))` is 4.94e-17 N. On held intermediate physical steps the changing normal gives at most 7.87e-6 N for that same held requested vector; no extra 1 kHz re-projection or torque update is introduced.

Closed native same-input/history replay yields **zero error** for original Amanhoud desired velocity, force decomposition, normal command and tank channels, and zero error against the exact Revised50 module output. Independent FF-formula reconstruction differs by at most 3.33e-16 N. This proves wiring and formula consistency on this trajectory; it is not an independent-repeat or universal-performance claim.

## Reproduction and evidence

The following is the already-executed command, from the C worktree; the runner rejects an existing output directory:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1 \
 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_amanhoud_mirror50 \
 --config configs/sphere_common_1000_500_v12p5_20261203.json \
 --reference /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_common_1000_500_v12p5_20261203/attempt01 \
 --out /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_amanhoud_mirror50_1000_500_v12p5_20261203/attempt01
```

`sphere_amanhoud_mirror50_readout` supplies pure closed-array analysis with the same `--out`, `--reference`, plus `--docs docs/sphere_amanhoud_mirror50_1000_500_v12p5_20261203`. It constructs no robot/model and integrates nothing. `READOUT_01.txt` retains one compact MROW and the three-way comparison; `METRICS.json`, `ADDON_REPLAY.json` and `EXTRA_CLOSED_CHECKS.json` retain full compact evidence. `MANIFEST.json` binds code, configs, evidence and raw chunk files by bytes/SHA; native NPZ is retained locally, not duplicated in git.

Four focused synthetic wiring tests pass with model/data/integration tripwires at zero. The first fixture run's missing slip field and floating-point exact-zero assertion are retained in `FOCUSED_TESTS_01.txt`; corrected fixtures passed in `_02`. The metadata preflight's initial non-UTF8 process-list decoding error is also retained; no physical run had begun. Raw failure logs intentionally retain their original whitespace. No runtime/controller correction or physical retry was needed.

Raw output occupies 49,426,432 allocated bytes (49,360,422 logical). Over 10 GB remained free at closure checking; no files were deleted. The original 1 GiB forecast and 512 MiB runtime reserve were preserved.
