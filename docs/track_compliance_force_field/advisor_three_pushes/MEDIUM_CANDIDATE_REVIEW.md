# Independent C medium candidate review — 2026-11-20

**Finding: the medium behavior is supported by actual C native records. Final mission and movie QA remain pending.** C cwd `/Users/carl/code/contactPassivity/results/worktrees/track-compliance` and branch `track/compliance` were asserted. This review used existing records, frozen central field algebra, FK and Jacobian queries; no dynamics, replay, controller computation, solver or hardware run was performed.

Let `S = results/track-compliance/outputs/force_field_v1/advisor_three_pushes`. Reviewed ON: `S/exploration/w1_gain0p1_medium/medium_selected`; OFF: `S/exploration/w1_gain0p1_medium_OFF`. Each contains 20,004 actual native intervals / 5,001 fast ticks, from 23.180 to 28.181 s. Medium is `[25.981,26.881)` s: 3,600 native intervals, followed by 1.3 s of actual released-input Track. Body `link4`, local point `[0.0035663333701911916,0.036660331846798816,0.11215833317286493]` m; static rank-one spring `K=10 ddᵀ N/m`, `D=0`, 0.1 m anchor offset, `d=[0.2990239565674143,0.9533354930388661,0.04166666666666664]`, ramp/hold/release 0.2/0.5/0.2 s. Both actual admission receipts and native onset H=8 mJ reconcile.

## Independent recomputation

Weight is 1, gain 0.1 m/s/N, deadband 0.1 N, full activation 1 N, target cap 0.04 m/s. For `r=|f|`, `u=clip((r−0.1)/0.9,0,1)`, activation is `a=u³(10−15u+6u²)` and `v*=a·0.04·tanh(0.1r/0.04)·f/r`. I called the frozen central [velocity_field](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/force_field.py#L63) for every native row. OFF's diagnostic uses `enabled=True` and **OFF's own actual current force**; its executed objective remains disabled. This reproduces the corrected RMS and supersedes the earlier capped-proportional approximation.

Signed travel is `sum((f/|f|)·vH·dt)`, preserving sign. RMS is `sqrt(mean(|vH−v*|²))`. All compared medium rows are Track/slide.

| Actual measurement | ON | OFF |
|---|---:|---:|
| Both-force >0.1 N intersection | 3,185 rows / 0.79625 s | same rows |
| Signed travel on that intersection, mm | 21.907443258 | 5.029067465 |
| Exact central vector target RMS, mm/s | 10.001755181 | 29.433841867 |
| Own force >0.1 N duration, s | 0.79625 | 0.80025 |
| Own force >0.1 N signed travel, mm | 21.907443258 | 5.030246878 |
| Own force >0.1 N central RMS, mm/s | 10.001755181 | 29.363211339 |
| Full interaction, own force >1e-6 N signed travel, mm | 21.800075123 | 5.120902455 |
| Exact full-window fixed-axis FK endpoint displacement, mm | 21.776085180 | 5.120925049 |
| Exact full-window world endpoint displacement, mm | [5.082104,21.050422,4.519205] | [3.740238,4.175193,0.531462] |

The common >0.1 N signed-travel gain is **+16.878375793 mm**, and RMS improves by 19.432086686 mm/s. Endpoint displacement and left-endpoint velocity quadrature are different measurements. Including every nonzero force, even below 1e-6 N, gives signed travel 21.782462833 / 5.122244887 mm; the force cutoff is therefore explicit above.

The inputs JSON files are byte-identical. All 11,204 pre-medium native rows are byte-identical across 29 named actual timing, q/q-end/qvel, action, force/point/velocity, work, bank, spill/credit, reference, phase and contact channels. First applied-torque divergence is native index 11,404 at 26.031 s; human force/velocity first differ at index 11,405, one native interval later. The spring responds to the changed robot motion, so post-onset force samples need not be identical. This ordering and the central objective checks support a field-induced response in this pair.

## Physical, command and account evidence

| Medium actual measurement | ON | OFF |
|---|---:|---:|
| Human force peak, N | 0.972879582 | 0.990537331 |
| Fn min / max, N | 9.232184005 / 10.082230233 | 9.932482551 / 10.069298736 |
| Logged endpoint Fn peak, N | 10.082596489 | 10.069585576 |
| Fn or endpoint Fn >15 N; Fn <5 N | zero duration | zero duration |
| Maximum TCP speed, m/s | 0.022106333 | 0.021057720 |
| Maximum joint speed, rad/s | 0.303603486 | 0.125802915 |

Every available native row passes amplitude, held-command, original 1 ms slew, 2 rad/s speed, 0.01 rad joint margin, workspace and 0.2 m/s TCP checks. Minimum joint-limit distance over each whole record is 0.081680100 rad. ON peak per-joint slew is `[132.801,25.289,24.144,11.596,4.375,0.170,0.0053] Nm/s`, below original `[300,300,250,250,200,150,150]`; OFF is lower. Source bounds are [FastLimits/configured_fast_limits](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/dual_fast_step.py#L44). FK reproduces all 20,004 logged human points and velocities exactly in each arm. No unexpected native contacts, q/reference discontinuity, native upper-force breach or Track contact loss was found. Both arms cover release+0.3 s and the full observed 1.3 s afterward with zero human force and Track/slide; ON post-release Fn is 9.907540–10.038928 N.

ON has **765 fresh commands** with actual torque minus saved nominal exceeding 0.01 Nm, peak 0.432800583 Nm. Of these, **761 have an active field objective**. Four release-tail commands at 26.827–26.830 s remain non-negligible with force 0.097990–0.084804 N and an inactive field; those four cannot be counted as active-field commands. In total, 796 active-field fresh records pass exact central [validate_record](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/force_field.py#L126), with actual source time/force/point/provenance and represented torque. Saved delta, soft rows and lexicographic budget reconcile. Over those records, saved nominal versus executed-linearized endpoint RMS is 10.043637 versus 9.954409 mm/s; this is a saved local prediction comparison, not an executed nominal counterfactual. GH and hard affine matrices/duals/IIS were not independently regenerated.

Outgoing `pH=−fH·vH` and actuator power identities pass. Raw-credit-aware local, boundary and global E/H reconstruction passes, including genuine paid receipts; maximum global E/H errors are 4.09e-14 / 7.81e-17 J ON and 1.43e-14 / 2.78e-17 J OFF. Whole-record available E minima are 2.960150365 / 2.949532901 J; H minima are 7.951288134 mJ in both. During medium ON receives 18.343840872 mJ through the human port and spills that incoming energy at capacity, with only 0.001607972 mJ positive outgoing work near release. Thus this medium supports force-following quality, not human-bank exhaustion or the third-push guard claim.

## Provenance and final scope

The ON screen explicitly resumes a complete prefix at 25.971 s (`RESUMED_SOURCE.json`). It lacks its own run/config.json and initial.npz; this review explicitly inherited those from `../prefix/config.json` and `../prefix/initial.npz` in memory. The production checker remains strict and does not silently inherit missing final artifacts. ON's saved prefix config declares `episode_names=[weak,medium]`, `strong_start_s=38`; OFF declares `[weak,medium,strong]`, `strong_start_s=6`. These are future schedule differences beyond this observed medium interval, but **exceed the sole maximum_s exception and prevent strict final protocol matching of these pilot roots**. No renderer-eligible PASS is issued for them.

The fresh `S/exploration/continuous_candidate_w1g10_D30` prefix was independently compared with the ON pilot: **first 20,004 rows through 28.181 s are byte-identical across the same 29 actual channels**, extending the archived 15-channel `FRESH_MEDIUM_PARITY.json` check. Its captured file had 24,000 rows through 29.180 s, invocation present, no RESUMED_SOURCE marker, and all three declared episode names with strong at relative 6 s. This independently reproduces the medium and post-release physical evidence in the fresh mission. The growing run is not frozen or certified by this prefix comparison; no third-push outcome is inferred.

All 158 frozen package source hashes and the common native model were verified. Relevant immutable SHA-256 bindings:

| Artifact | SHA-256 |
|---|---|
| ON run/physical_log.npz | `a8850b2cdbdae9104d93c4c79815992f144894b301bcfd3f14832eaa622bb801` |
| OFF run/physical_log.npz | `20290e774497fab96c5a432546a3162c648ead0fd26e90fb6a323e5c11ad7802` |
| Shared run/inputs.json | `98253f0538ce726f916064eeb7358d06412263e193d1359082a94f4d29cedecf` |
| ON run/ticks.json | `c5a1c22b0748f042be0d575b74f54e941d7268d394f36b7f8ef0f062728f8d0d` |
| OFF run/ticks.json | `dc30b78fc3ff7218fb5a9aa21400e21af5ea449d8f6d96337053403f3832a88d` |
| ON inherited ../prefix/config.json | `4e029dcbcabee4bc6b4df1ad492935da99aaf04dd0bd9af9e335090da800284c` |
| OFF run/config.json | `783ff9dc254fdc8182b5876e36d1aa3b394a427cd02a5136a5254d2d9200520d` |
| Common native_model.mjb | `e000a2f824c8ded27174cfe5015ecd4ba345367ccdf3c7a7d59d75d1ed987d3f` |
| Frozen force_field.py | `489a022db9162f35cdfd753e0555969ed64f078d1cc6687b53ae338e68e28128` |

No A film or A result is attributed to C. Neither final movie-SHA review cycle is completed. First actual human guard, physical Brake/Delay chronology, legitimate restoration, Recover and post-handoff wiping still require the completed, frozen fresh C run and export. Finite native advisory evidence does not establish a formal passivity or uniform backup guarantee.
