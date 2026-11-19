# Final constant-10 N, independently refilled 200 mm demonstration

**PASS in the declared finite simulation scope.** One uninterrupted actual native mission; no inserted diagnostic state or in-run account reset. Exactly three planned human windows, all admitted from actual full8mJ in capturedTrack, and exactlyzero raw human force outside them. All40 independent reader checks and all built-in physical/event checks pass.

Executed physics source: `a8e1bd9` on `research/kuka-dual-ledger-stage1-20261118`. Accepted Stage8 base `302770c7e50da06715c8100db4f89c4b2f1a4649` and all earlier artifacts remain. Legacy Stage8 and explicit legacy input/duration options remain selectable.

## Configuration and actual rounds

Command diameter0.200m/radius0.100m, original centre, period30s and reference tangent speed20.943951mm/s. Track and captured-circle force target is exactly10.000N (force amplitudezero before controlled warmup). Recover uses the verified normal approach then a1.2s C2 ramp from measured contact force to10N with zero endpoint force slope/curvature. Brake/Yield have no normal-force tracking objective.

Admission: availablebE3J (Ec4J,Emin1J), upper availableEcapacity8J (Ec cap9J). Human initial/cap/target all8.000mJ. Dissipation credits remainzero; actual negative actuator work alone can replenishE. Independently sampled no-contact dwell0.300s; conservedE→H payments at most0.030mJ per10ms opportunity (3mJ/s), never in contact or after latch.

| Round | Actual human window [s] | Peak human force [N] | QP >.01Nm [ms] / peak [Nm] | FullBH again [s] |
|---|---:|---:|---:|---:|
| weak | 53.181–53.781 | 0.062074 | 0 / 0.000000 | 54.211 |
| medium | 57.181–57.781 | 0.687588 | 218 / 0.193717 | 59.441 |
| strong | 61.181–62.481 | 0.932833 | 445 / 0.213120 | 64.500 |

Weak/medium use.1/.4/.1s ramp/hold/release; strong.25/.8/.25s. The known link5 material point is local(0,.04,.12)m; each stationary smooth hand anchor is offset opposite its actual onset material-point velocity. WeakK/D4/.5; medium48/6; strong40/5 (N/m,Ns/m), offsets5/5/10mm. Medium is explicitly2x its original human-model strength; robot gains/limits are unchanged. The original and1.5x probes gave0/28ms meaningfulQP; selected2x gives218ms. This is input calibration, not a matched controller ablation.

Medium correction occurs withBH≥4.261435mJ and rawHguard margin≥2.771268mJ; all218 corrected ticks satisfy the declared ample-budget readout. Both weak and medium refill while remainingTrack. Each new immutable hand program is installed/certified one fast tick before onset; onset again checks actual fullBH, Track, rawguards and pair continuation. A paid task prefix is reused only with exact command binding, both full-gap/incremental account resettlement and verified zero-optimum rows.

| Payment group | Mode | First–last [s] | Count | Paid [mJ] | Dwell at first payment [s] |
|---|---|---:|---:|---:|---:|
| weak | Track | 54.081–54.211 | 14 | 0.405478 | 0.300 |
| medium | Track | 58.081–59.441 | 137 | 4.096279 | 0.300 |
| strong | Yield | 62.830–64.500 | 168 | 5.017282 | 0.349 |

## Actual supervisor and accounting evidence

GenuineHrawguard61.729s → strict ordinaryYield62.210s → paid/full Recover64.500s → measured-captureTrack67.000s. FreshErawguard114.251s directly fromTrack → strict permanently latchedTerminalYield114.412s → end116.912s after2.5s quiet observation. No candidate-failure/fallback events, post-latch payments, new contacts or restart.

AtHguard,BH1.967322mJ ≤ raw1.982237mJ (pairedRH.832237mJ+etaH1.150mJ; packet age9ms). AtEguard,bE.057224456J ≤ raw.057414032J (pairedRE.042414032J+etaE.015J; packet age11ms). Rawguards remain independent of rate-limited QP shaping. These empirical margins are not physical floors or a uniform timing bound.

Actual ordinary and terminal Brake spans are.481/.161s including the held1ms prefix, with.48/.16s selected deceleration. Extra candidate durations.40/.48/.64s use the exact existing fixedpiY request,bias−20M(q)v, with unchanged.03rad/s stopped-entry and all original physical/ledger/power checks. No additional Yield hand window is synthesized in this scenario.

| Quantity | Measured |
|---|---:|
| Mission / native / fast samples | 93.732s / 374,928 / 93,732 |
| Offline wall time | 1985.957s (33.10min) |
| Minimum availablebE / BH | 18.413906 / 1.130758mJ |
| Signed actuator / outgoing human work | 2.203866140J / 9.519039124mJ |
| Paid transfers / controller spill / human spill | 9.519039124mJ / 0.768200915J / 0 |
| Maximum ledger closure | 1.71e-13J |
| IndependentE/H reconstruction error | 2.06e-13 / 7.11e-17J |

Both Yield observations have sampled max positivepH and positive work exactlyzero. OrdinaryY actual deflection.943986mm over2.29s; quiet terminal.030482mm over2.5s. These are actual displacements including coast, with no new counterfactual or terminal active-backdrive claim. The same fixedpiY and Stage8 active-compliance evidence are preserved. End balances:bE18.413906mJ,BH8mJ. The stop is reserve-triggered while both physical zero floors remain positive.

## Tracking, geometry and force qualification

The native first30s nominal lap has measuredXY spans 200.075324×200.053811mm, actual tangent mean20.951568mm/s, XY pathRMS0.106288mm. Whole collision+visual tool footprint clears the finite table edge by at least40.842672mm at all native samples. Peak tool speed0.027885m/s (<.2); joint speed0.451189rad/s; joint position margin0.071680rad; torque utilization17.1688%; maximum slew300Nm/s within original numerical tolerance. Unexpected contactszero.

Error below is rawFn−Fd at exactly aligned1kHz control ticks, no filtering/interpolation across modes. Fn is native actual task contact force, positive compression. Nominal PI feedback uses the latest ideal correctedFT signal (native evaluation about.25ms earlier); no artificial signal filter is added. Recovery goals are reconstructed from saved C2 algebra because the legacy planner logs its target one step AFTER the timestamp. Position-only approach and reference-free Brake/Yield are excluded.

| Force-active interval | RMS [N] | Peak absolute error [N] |
|---|---:|---:|
| First30s nominalTrack | 0.009957 | 0.014327 |
| weak, Track portion only | 0.005463 | 0.007616 |
| medium, Track portion only | 0.100865 | 0.225954 |
| strong, Track portion only | 0.262147 | 0.424435 |
| Recover C2 force ramp | 0.239518 | 1.003416 |
| Recover captured-circle settling | 0.007732 | 0.012608 |
| All post-RecoverTrack | 0.039989 | 3.690416 |

Before the first lateE-relatedQP at114.227s, post-RecoverTrackRMS is.009832N, peak.015468N. The last24ms contain11 correctedTrackticks; nativeTrack minimum6.244147N and maximum11.816691N (114.247750s,Fd10N), native absolute error3.755853N. This larger late-budget deviation is retained, not hidden by averaging or calling the15N cap the desired force. All nativeTrack samples remain inside the original6..15N hard band. No causal share of QP, slew and contact dynamics is inferred without an ablation.

## Artifacts, reproduction and scope

All paths below are under `results/stage9_constant_rounds_20261119/`.

| Artifact | Bytes | SHA256 |
|---|---:|---|
| `visuals/KUKA_200mm_constant10N_rounds.mp4` | 13,439,480 | `5f3b844514dff891c7c70b7683b7bf703642d5b1b0aaa97898d40330464b8f1a` |
| `visuals/medium_QP_refill_025x.mp4` | 1,391,639 | `3855195866e2a0586f74bd09498c3b7e50da647fc20d32dd3a0a56005985e0c3` |
| `visuals/constant10N_rounds_diagnostics.png` | 293,646 | `72bb4a8b6874d14fee4cc2b4842e67717e45a52b00880fb62ed05fb8d646e0de` |

Full video:1280×720,20fps,1875/1875 decoded frames,93.75s playback of93.732s simulation. Medium/refill slow clip:209/209 decoded frames,10.45s at explicitly labeled.25x, actual57.031–59.641s. Both use exact recorded left poses/timestamps, no dynamics or interpolation. Selected decoded frames at mediumQP, HBrake, Yield, Recover, capturedTrack, EBrake and TerminalYield were visually inspected.

Canonical source/config/native tape/events/payments: `continuous_three_rounds/`. Independent40-check audit:`final_evidence.json`; compact qualified figures:`final_doc_metrics.json`; artifact hashes:`manifest.json`. Failed/aborted probes, source copies and the first verified-prefix video remain. See INVESTIGATION.md for the rejected stop family, actuator-realization mismatch and removal of inherited ungated contacts.

```sh
cd /Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118
PY=/Users/carl/code/contactPassivity/.venv/bin/python
caffeinate -i $PY -m kuka_table_sim.stage9_study --medium-strength-scale 2 --brake-duration-profile extended --out results/NEW_three_rounds
$PY -m kuka_table_sim.stage9_evidence --results results/NEW_three_rounds --out results/NEW_audit.json
$PY -m kuka_table_sim.stage9_visuals --results results/NEW_three_rounds --out results/NEW.mp4 --plot results/NEW.png
$PY -m kuka_table_sim.stage9_visuals --results results/NEW_three_rounds --out results/NEW_medium025.mp4 --start 57.031 --end 59.641 --playback-rate .25
$PY -m pytest -q
```

Final frozen-source regression:731passed in539.74s. Focused relevant checks:124passed in41.90s (including original Stage8 cache/strategy regressions); raw1ns-time/zero-force and complete-record scope checks included. Exact late-state realization test verifies10planned commands=certified commands and40actual native substeps, while retaining the original solver/constraint/slack/objective tolerances.

This is finite deterministic offline MuJoCo evidence. Native contact dissipation is not certified and receiveszero credit. No uniform uncertainty/asynchrony/intersample guarantee, realtime performance, hardware readiness or injury-prevention claim is made. No hardware, network upload, push or merge occurred. Artifacts are local; no delivery/receiver acceptance is inferred.
