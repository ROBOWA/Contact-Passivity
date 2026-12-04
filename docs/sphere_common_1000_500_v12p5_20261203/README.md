# Sphere speed pair: 10 → 12.5 mm/s

Both new cold runs completed 60 s, with 60,000 MuJoCo steps and 30,000 synchronous DS/impedance/torque updates each; process 6290 exited 0. Exactly two new trajectories were executed. The two original 10 mm/s trajectories were only read again. No physical/runtime failure or retry occurred.

Run source commit: `1b9e00fd79e29a900649cc7d1ac33a970b06a0b5`. Inherited common-rate runtime: `a6450f07e368a51df92888d0579b67d467b14ee3`; sphere controller/geometry provenance: `dd108f67351543644059942179aefcd79c450f6f`. All 14 inherited source/config/model pins remain exact. The new wrapper invokes the unchanged `sphere_common_hz.run_case`; the resolved global and per-method configurations differ from the old pair only at `speed_m_s`, 0.010 → 0.0125. Full initial robot/controller/sensor/noise records match the originals exactly. No trajectory state is restored.

Common plant: tool-only analytic sphere KV, sphere radius 1 m, material-contact horizontal circle radius 80 mm, tool radius 9 mm, centre xy (0.55, 0) m, contact-circle height 0.15 m, stiffness 38,000 N/m, damping 40 Ns/m, friction 0.15. Physics dt=1 ms, control dt=2 ms. Same seed 3122026 and 0.01 N/axis sensor noise; native noise SHA256 `b6c24702a1fafdb260cea912d9139faca24780ed3348e4ccba5593b43c4989bc`. Geometry, finite minimum-rotation orientation servo, gains, torque amplitude/slew, contact/estimator clocks and other guards are unchanged. No human force or dual-account QP/Brake was added; QP/Brake call counts are zero. Amanhoud retains its existing 60 J single tank; revised DS uses no tank.

## Closed native results

The steady scoring population is every native START sample in [10,60), 50,000 per trajectory, retaining low/negative speed and force excursions. It is the user-requested fixed window, not a claim of continuous settling. Fn error uses 10 N. Speed error uses each run's own target (old 10, new 12.5 mm/s). Speed is actual material-point velocity projected on the positive horizontal circular tangent. Radius error uses actual loaded material-point positions. Sweep sums signed START→END phase increments only on physically loaded intervals at both endpoints; reverse motion remains included.

| Method; target mm/s | Mean speed mm/s | Speed RMSE mm/s | Mean true Fn N | Fn RMSE N | Loaded radius RMS mm | Loaded net sweep deg |
|---|---:|---:|---:|---:|---:|---:|
| Amanhoud; 10 (existing) | 3.551665 | 6.798425 | 10.050872 | 0.227274 | 12.510484 | 174.917291 |
| Amanhoud; 12.5 | 4.441290 | 8.228077 | 9.978091 | 0.161090 | 8.649162 | 210.505799 |
| Revised 50%; 10 (existing) | 8.230820 | 3.681281 | 10.025700 | 0.460655 | 0.079198 | 348.995202 |
| Revised 50%; 12.5 | 10.522159 | 3.891283 | 9.988837 | 0.465722 | 0.055822 | 445.677069 |

The new Amanhoud run first touched at 0.410 s, switched 3→10 N at 0.422 s with no reversal, and entered the ±0.5 N band at 0.612 s, confirmed at END 1.112 s and retained through 60 s. Peak true force was 15.007784 N at 0.442 s. The conservative START-or-END interval envelope exceeds 15 N on [0.441,0.444), 3 ms; native START samples alone exceed it for 2 ms. This is preserved under the same observation-only 15 N policy. No force clipping was introduced. It stayed in contact after first touch, covered 58.474% of a net lap, and did not complete a circle.

The new revised run first touched at 1.047 s; controller contact confirmation was 1.086 s and full 10 N command was first applied at 3.086 s. It stayed in contact after first touch, completed the first net circle at END 48.856 s and reached 123.799% by 60 s. Peak true force was 11.464618 N at 32.807 s. Its first ±0.5 N/0.5 s band was [29.310,30.072), confirmed at END 29.810 s; the band was not maintained to the endpoint. Steady signed speed spans −4.323059 to 25.683708 mm/s, so the higher mean must not be described as uniformly smoother tracking. Its steady force RMSE slightly increased.

New steady FT RMSEs are 0.161468 N (Amanhoud) and 0.465888 N (revised). Steady orientation RMS/max are 0.053710/0.107131° and 0.127780/0.344869°. Loaded radius maximum absolute errors are 13.151294 mm and 0.287472 mm. Physical contact fractions over the complete cold runs are 99.3167% and 98.2550%; neither exited contact after entry.

Actual torque is held exactly on all 30,000 intermediate physical steps per method, including held auxiliary torque components. No amplitude limiting occurred. Slew limiting occurred on 22,203/30,000 Amanhoud and 27,006/30,000 revised control updates (old: 23,099 and 28,173); the actual slew/limit maximum is 1 within floating precision. Maximum absolute joint torques are 68.088846 and 71.404623 Nm (J2), maximum amplitude-limit fractions 0.212778 and 0.223139. Detailed per-joint values and positive speed/joint/workspace margins are in `SOURCE_AND_ACTUATOR_CHECKS.json`. These observations alone do not isolate the cause of speed error.

## Actual speed binding and scope

All 30,000 issued fields per arm reconstruct at numerical precision from the configured 0.0125 m/s, with no hidden 0.010 m/s constant or double scaling. Amanhoud's existing scalar scales its complete normalized approach/radial/tangential field, not an independently adjustable tangent component. Revised DS changes its tangential scalar; radial gain remains 6/s, while direction-dependent drag compensation follows the resulting field. These original semantics were preserved. `SPEED_BINDING.json` also reconstructs the two old fields at 0.010 m/s.

Target speed increased 25%. Actual mean speed/target is 35.530% (Amanhoud; old 35.517%) and 84.177% (revised; old 82.308%). Both means increased; absolute speed RMSE against the new target also increased. There is one deterministic paired run per method/speed, not independent repetitions or a general superiority/stability claim.

## Files and observed commands

Worktree: `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`.

New output, including complete lossless native logs:
`results/track-compliance/outputs/sphere_common_1000_500_v12p5_20261203/attempt01/`

Existing reference (unchanged):
`results/track-compliance/outputs/sphere_common_1000_500_20261203/attempt01/`

The command below is the already-executed invocation, not an instruction to rerun it. The wrapper rejects an existing output directory.

```sh
cd /Users/carl/code/contactPassivity/results/worktrees/track-compliance
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1 \
 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_speed_pair \
 --config configs/sphere_common_1000_500_v12p5_20261203.json \
 --reference /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_common_1000_500_20261203/attempt01 \
 --out /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_common_1000_500_v12p5_20261203/attempt01
```

Closed analysis invocation, completed once with exit 0:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_speed_readout \
 --out results/track-compliance/outputs/sphere_common_1000_500_v12p5_20261203/attempt01 \
 --reference results/track-compliance/outputs/sphere_common_1000_500_20261203/attempt01 \
 --docs docs/sphere_common_1000_500_v12p5_20261203
```

`READOUT_01.txt` retains the two machine-readable VROW lines. Per-method `*_METRICS.json`, `PAIRED_COMPARISON.json`, `OLD_NATIVE_RECHECK.json`, `SPEED_BINDING.json`, launch/console/exit receipts and `CLOSURE.json` provide the compact evidence. `MANIFEST.json` binds all new source/config/docs and raw files by byte count and SHA256; NPZ files remain local and are not duplicated in git.

The operational log forecast was 256 MiB, based on the old same-schema pair's 91,426,816 allocated bytes; the unchanged runtime free reserve is 512 MiB. The original config's historical 1 GiB forecast metadata remains present and is explicitly superseded only for this wrapper's prospective storage check. No data was deleted and no physical guard changed. New raw output occupies 91,676,672 allocated bytes (91,570,860 logical). Closure records the current free space; later docs/git and concurrent filesystem activity can cause a small additional change.
