## Numeric comparisons / 七轴数值比较

All table values are saved measurements. Force RMS is native Track-only where the compact source provides it; per-case control-tick RMS is explicitly retained under its own scope in cases.csv. Reference-free Brake/Yield samples never become10N tracking errors. A dash means unavailable/unexecuted, not zero.

### Speed / 速度

| Factor | Command / actual mean mm/s | Track ms | Fn RMS N | XY path RMS mm | Applied QP ms / peak Nm | min BH mJ | Actual result |
|---:|---|---:|---:|---:|---|---:|---|
| 0.5 | 10.472 / 10.48 | 240 | 0.0040716 | 0.017169 | 0 / 0 | 7.7753 | Track complete, zero QP |
| 1 | 20.944 / 21.104 | 240 | 0.0085042 | 0.12595 | 15 / 0.12364 | 7.5395 | Track complete + QP |
| 1.5 | 31.416 / 35.435 | 240 | 0.10645 | 0.78597 | 81 / 0.38586 | 7.1454 | Track complete + QP |
| 2 | 41.888 / 46.052 | 100 | 0.67136 | 0.89495 | 69 / 0.6 | 7.0498 | successor reject → backup |

All four request240ms;2× completes only100ms before a rejected successor. Actual2× fallback force≤12.494452N and floors≥2.716895J/7.049832mJ; the candidate’s hypothetical.201407m/s stop is not an applied violation. The separately tested1.5× case completes240ms with Fn RMS.106450N rather than.671360N over the2× Track prefix. This is an empirical speed-planning mitigation for these sources, not a uniform cutoff.

### Direct magnitude / 力幅值

First task phase. Rows0–32N use forearm link5, fixed world+Y; declared100/500N overload rows use tool, fixed world−Z. Declared peaks are not necessarily reached by a halted trace. “Backup yes” is a separate initial hypothetical trajectory, not permission to apply the failed nominal screen.

| Site / world direction | Declared N | Actual peak N | Nominal240ms screen | Separate backup | First failed native row/time [s] |
|---|---:|---:|---|---|---|
| forearm / plusY | 0 | 0 | yes | yes | none / — |
| forearm / plusY | 0.2 | 0.2 | yes | yes | none / — |
| forearm / plusY | 2 | 2 | yes | yes | none / — |
| forearm / plusY | 5 | 5 | no | yes | human_floor / 23.36875 |
| forearm / plusY | 8 | 8 | no | yes | human_floor / 23.34575 |
| forearm / plusY | 12 | 12 | no | yes | human_floor / 23.35525 |
| forearm / plusY | 16 | 16 | no | yes | human_floor / 23.382 |
| forearm / plusY | 32 | 32 | yes | yes | none / — |
| tool_tcp / minusZ | 100 | 8.3556 | no | no | force_endpoint_upper_N:0 / 23.21175 |
| tool_tcp / minusZ | 500 | 8.0261 | no | no | force_endpoint_upper_N:0 / 23.2065 |

The2N nominal screen is viable for this finite case while the separate applied filter replay rejects a solved native-force endpoint candidate and uses its verified backup. That distinction points to candidate/model/verification behavior, not physical impossibility. The32N nominal screen is also finite-pass in this sparse source, whereas5–16N hit the human account: signed work and induced motion need not be monotone in force magnitude. It is not an applied32N supervisor envelope. Declared100/500N tool−Z screens fail before reaching those peaks.

### World / task-basis directions / 方向

World±X/±Y/±Z coverage is supplemented by7 fixed source-task-basis directions: ±tangent, ±radial, ±normal and a45° oblique. At source phase2.925869958rad, T=(-.214053,-.976822,0), R=(-.976822,.214053,0), N=(0,0,1). These are fixed WORLD vectors during each pulse, not rotating task-frame forces.

| Applied task-basis case | N | QP ms / peak Nm | min BH mJ | Track force RMS N | Result |
|---|---:|---|---:|---:|---|
| actual_oblique45_0.2N | 0.2 | 0 / 0 | 7.7381 | 0.006885 | Track complete, zero QP |
| actual_oblique45_2N | 2 | 161 / 0.6 | 7.144 | 0.30944 | Track complete + QP |
| actual_tangent_plus_2N | 2 | 21 / 0.6 | 8 | 0.083093 | LP hard conflict → backup |
| actual_radial_plus_2N | 2 | 33 / 0.46622 | 8 | 0.2891 | Track complete + QP |

Same known direct pulse for these fixtures: delay20ms, ramp50ms, plateau100ms, release50ms; intended Track240ms, with finite Brake/Yield continuation when invoked. All7 task-basis nominal screens plus backups pass;3/4 task-basis applied fixtures completeTrack, one uses verified fallback. No millimetre causal-deflection claim follows without a matched no-human trajectory.

### Four known material points / 四个物质点

Same source phase and world+Y2N; `JH^T unitY` is the actual generalized wrench map in Nm/N, showing why one EE Jacobian cannot stand in for all sites.

| Site | JH^T unitY [7 components, Nm/N] | Initial power direction | Applied QP ms | Result |
|---|---|---|---:|---|
| forearm | [0.37, -0.00886, 0.28, 0.00355, -0.0032, 0, 0] | opposing | 0 | native prefix reject → backup |
| tool_tcp | [0.431, 0.0107, 0.475, 0.0227, 0.202, -0.0326, 5.55e-17] | opposing | 0 | LP hard conflict → backup |
| intermediate | [0.156, -0.0208, -0.00328, 0, 0, 0, 0] | assisting | 21 | LP hard conflict → backup |
| proximal | [0.0148, -0.00123, 0, 0, 0, 0, 0] | assisting | 0 | Track complete, zero QP |

Tool/intermediate hard-affine conflicts are independently checked by the original hard LP and actuator/geometry group diagnostics. The forearm opposing case has a feasible hard LP but nonlinear prefix rejection; transverse+X has feasible hard LP yet numerical/primal rejection. Neither is relabeled a true empty hard set.

### Account headroom / 储能裕量

| Case | Initial bE / BH [mJ] | Initial raw E/H switch [mJ] | First actual guard elapsed ms | QP ms | Result |
|---|---|---|---|---:|---|
| headroom_H_above | 3000/1.151 | 45.47099/1.15 | none | 0 | Track complete, zero QP |
| headroom_H_below | 3000/1.149 | 45.47099/1.15 | human / 0 | 0 | raw guard protection |
| headroom_E_above | 45.48099/8 | 45.47099/1.15 | controller / 1 | 1 | raw guard protection |
| headroom_E_below | 45.46099/8 | 45.47099/1.15 | controller / 0 | 0 | raw guard protection |
| headroom_both_above | 45.48099/1.151 | 45.47099/1.15 | controller / 1 | 1 | raw guard protection |
| headroom_both_below | 45.46099/1.149 | 45.47099/1.15 | controller / 0 | 0 | raw guard protection |
| headroom_H_zero | 3000/0 | not initialized | none / initial refusal | 0 | initial refusal, no QP |

H above/below differ by±1µJ around 1.150mJ. E above/below differ by±10µJ around 45.470992mJ; the initially-above E case crosses on the next settled tick. Both-below dispatches E priority. H=0 with the known future pulse has no admitted initial common backup: no command/QP is dispatched. Physical floors remain0, independent of these shaping/switching coefficients.

### Separate realized contact axes / 接触参数

| Plant parameter | Levels | Native Fn RMS range N | XY path RMS range mm | Applied peak delta range Nm | min BH mJ |
|---|---|---|---|---|---:|
| Friction multiplier | 0.6,0.8,1,1.2,1.4 | 0.0085028–0.0085068 | 0.12595–0.12596 | 0.12361–0.1237 | 7.5395 |
| Native virtual normal stiffness | 0.6,0.8,1,1.2,1.4 | 0.0084417–0.0086673 | 0.12145–0.26488 | 0.12273–0.12587 | 7.5393 |

Loaded contact-axis records 10, requestedTrack completions 10. The completed canonical10 each have15 correction ticks above.01Nm; if this count is incomplete, remaining cases are PENDING. Predictor remains nominal friction and(.021,1) solref; the actual compiled plant is independently verified. Stiffness uses fixed native time constant.020s and damping coefficient with dampratio=1/sqrt(kfactor); it is only a virtual coefficient at equal impedance/residual.

### Causal FT noise / 因果FT噪声

| sigma N / seed | Empirical injected RMS N | Native Track Fn RMS N | Native Fn min/max N | QP ms / peak Nm | min BH mJ |
|---|---:|---:|---|---|---:|
| 0 / 17 | 0 | 0.013503 | 9.9867/10.036 | 15/0.126 | 7.9113 |
| 0 / 29 | 0 | 0.013503 | 9.9867/10.036 | 15/0.126 | 7.9113 |
| 0.1 / 17 | 0.099992 | 0.042071 | 9.9096/10.14 | 15/0.12599 | 7.9113 |
| 0.1 / 29 | 0.10716 | 0.048717 | 9.8807/10.1 | 15/0.12598 | 7.9113 |
| 0.3 / 17 | 0.29997 | 0.11744 | 9.7447/10.368 | 15/0.12595 | 7.9113 |
| 0.3 / 29 | 0.32148 | 0.13679 | 9.7132/10.303 | 15/0.12595 | 7.9113 |
| 0.6 / 17 | 0.59995 | 0.20892 | 9.601/10.519 | 15/0.12583 | 7.9113 |
| 0.6 / 29 | 0.64296 | 0.21739 | 9.556/10.441 | 15/0.12588 | 7.9113 |

Loaded canonical causal grid: 8 actual records, 1920 native samples. The completed8-case grid contains480 actual one-tick decisions/1920 native samples and all 8×6 causal checks pass; otherwise completion remains PENDING. Observed60ms per case is not a complete force episode; source FT age.250ms. Realized RMS can differ from sigma for only60 deterministic samples. No finite Gaussian sample set proves a probability/uniform passivity bound.
Measured mitigation: the abandoned15ms-ramp sigma0 attempt rejects a candidate whose native endpoint force is15.247474N; actual maximum13.961454N remains protected by stored fallback. The50ms-ramp sigma0 pilot completes60msTrack, actual Fn≤10.036236N. Better derivative modeling, bounded estimator work error, actuator-consistent stop planning and robust intersample margins are proposed work, not silently enabled repairs.

### Human-force estimate proxy / 人端估计代理（NOT APPLIED）

These8 rows start at one exact replayed state t23.237s, phase2.938017rad; true known force is.2N world+Y and true pH3.054694mW. Only current/past scalar synthetic estimates and their1ms difference are perturbed. Known contact and material point/JH remain exact. No candidate is physically applied or settled; this is not a new deployable estimator.

| sigma N / seed | Estimated human force norm N | Estimated pH mW | Candidate delta Nm | H slack W/s | Max prefix work error µJ | Decision |
|---|---:|---:|---:|---:|---:|---|
| 0/17 | 0.2 | 3.0547 | 0 | 0 | 0.86544 | candidate_admissible_not_applied |
| 0/29 | 0.2 | 3.0547 | 0 | 0 | 0.86544 | candidate_admissible_not_applied |
| 0.1/17 | 0.2487 | 3.7985 | 0 | 0 | 0.86102 | candidate_admissible_not_applied |
| 0.1/29 | 0.27768 | 4.2411 | 0.29979 | 1.1709 | 1.6817 | candidate_admissible_not_applied |
| 0.3/17 | 0.34609 | 5.286 | 0 | 0 | 1.5883 | candidate_admissible_not_applied |
| 0.3/29 | 0.43303 | 6.6139 | 0.29979 | 3.8683 | 5.0418 | candidate_admissible_not_applied |
| 0.6/17 | 0.49218 | 7.5172 | 0 | 0 | 3.1757 | candidate_admissible_not_applied |
| 0.6/29 | 0.66607 | 10.173 | 0.29979 | 7.9028 | 10.073 | candidate_admissible_not_applied |

Loaded candidate-only records: 8. The completed8-row sensitivity admits all 8 through original native prefix+successor without application. At sigma.6/seed29 the recorded force estimate is.666068N, pH estimate10.173170mW, estimated force-rate542.914N/s and H shaping slack7.902759W/s; maximum prefix work prediction error is10.073µJ. If those sources are absent this comparison remains PENDING. H slack is a power-rate quantity, not joules. Point/JH uncertainty and conservative joint uncertainty-work bounds remain absent. These candidate records are excluded from actual-controller counts.

