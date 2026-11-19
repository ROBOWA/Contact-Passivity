# Stage 10 — KUKA 200 mm / 10 N: measured evidence / 实证报告

**Completed finite simulation; 40/40 saved-evidence and 17/17 independent native checks pass. The 3 mm matched displacement target was not met.**

本报告区分实际执行、未施加的候选、独立 nominal screen，以及数值/物理拒绝后已验证的保护轨迹。通过有限原生采样检查不等于连续时间或真实机器人保证。

## Setup and provenance / 配置与来源

Accepted Stage9 baseline `3d38cc1a5dd6f0dda37670fae7e5d0dd59822d67` is preserved, with 40/40 evidence checks, 731 full / 124 focused tests. Stage10 full regression: 802 passed in 514.73s; later added reader tests are recorded separately in the final test logs, not retroactively included in 802.

Commanded circle radius 0.100 m / diameter 0.200 m, original centre, period 30 s, nominal tangent speed 20.943951 mm/s. Track and captured recovered circle have exactly 10.000 N target. Recover includes verified normal approach plus C² force ramp; Brake, Yield and permanently latched TerminalYield use the same fixed compliant torque policy, without a 10 N tracking objective.

Available banks start bE=Ec−Emin=3 J and BH=8 mJ; caps 8 J/8 mJ, BH refill target 8 mJ, both hard floors 0. No-contact dwell 0.300 s, paid E→H rate 0.003 J/s. Disengagement uses independently known input activity, never pH=0 or zero initial ramp force. Each later primary onset requires actual full BH, Track/capture readiness, dwell and a verified joint continuation. There are exactly three actual gated input windows; raw human force is zero outside them.

Full source interval [23.180000000019668, 116.86099999896457] s, duration 93.681 s, wall computation 2014.8511 s; 374724 native 0.25 ms samples / 93681 fast 1 ms ticks. Measured offline computation is not a realtime claim.

Executed source archive: `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/stage10_enhanced_20261119/enhanced_three_rounds_sources`; declared 124 copies match their recorded hashes. The archive records base HEAD `3d38cc1` plus frozen Stage10 changes; the later reader HEAD `4812a834b0543dd6adb3e83048b4be2207ba0571` is not relabeled as the loaded engine revision. All source hashes, configurations and output hashes are in `source_manifest.json`.

## Mechanism and equations / 如何解释能量与QP

For actual force on the robot at known material point, vH=JH(q)qdot and pH=−fHᵀvH. At nonzero force write sH=(fH/||fH||)ᵀvH, hence pH=−||fH||sH. Motion along the applied force has sH>0 and charges BH; opposite motion has pH>0 and spends it. Force norm alone does not determine energy drain or QP size. At zero force pH=0, but activity still follows the actual branch/window. Human point, task contact point and TCP velocities are distinct.

For each executed native substep, Pa=tau_actualᵀqdot including realized gravity compensation, amplitude/slew and queued commands. The ledger is bE⁺=bE⁻+credited_dissipation−actual_actuator_work−upper_E_spill−paid_Delta, and BH⁺=BH⁻−signed_human_work−upper_H_spill+paid_Delta. Transfers debit E and credit H atomically; no physical state jump. Physical native contact dissipation is not certified, so dissipation credits are exactly zero. Lower floors are verified, never clipped or reset.

Both reserves come from one common realized continuation including pending/held prefix, chosen Brake and finite fixed-Yield segment: Ri=max(0, all prefix cumulative debit_i). Raw switch theta_sw_i=Ri+eta_i uses the latest received packet; etaE=15 mJ and etaH=1.15 mJ are empirical configured margins. The shaping theta_QP is independently initialized on QP activation and then slew-limited; its slew does not delay raw E-first/H-second guards. A reserve scalar does not by itself prove successor feasibility.

The torque QP lexicographically minimizes normalized weighted nonnegative soft H/E slack, then the positive-definite task/torque correction objective at the optimal slack cost. H slack has units W/s and E slack W; neither is energy. Inactive human branch has no human soft row/slack. True account prefixes, geometry, torque and slew remain hard with no slack. An independent original-plant prefix replay and joint successor continuation can reject a solved candidate. Hard affine LP conflict, numerical failure, native-prefix rejection and successor rejection are distinct.

BH is a separate human-port budget, not an extra term silently added to mechanical storage. Exact ledger closure verifies bookkeeping; uncertified native contact storage/dissipation and absent uniform intersample bounds prevent promoting these measurements to the full continuous mechanical theorem.

## Continuous enhanced run / 连续强化演示

| Round | Actual active interval s | Native human force norm N | Track QP >0.01 Nm | Peak applied delta Nm | min BH during correction mJ | Full BH again s |
|---|---|---:|---:|---:|---:|---:|
| weak | 53.181–53.781 | 0.062073698 | 0 s | 0 | — | 54.211 |
| medium | 57.181–57.581 | 7.7732826 | 0.189 s | 0.095690377 | 4.9874989 | 59.231 |
| strong | 61.181–62.481 | 0.93294538 | 0.445 s | 0.213064 | 1.9826998 | 64.5 |

Weak stays nominal. Medium remains Track throughout; all 189 ms meaningful correction have BH≥4.987499 mJ and raw-H headroom≥3.381920 mJ. Strong has 445 ms applied correction before the actual human raw guard. Round names denote their role, not monotonically increasing force norm: the enhanced medium is primarily lateral and has a larger force norm than the strong pulse.

All later onsets occur from actual 8 mJ. Weak is full at 54.211 s; medium at 59.231 s; after strong, BH becomes full at 64.500 s during ordinary Yield. Recover begins only after admitted payment and proceeds through normal approach/ramp/capture, with captured Track rejoin at 67.000 s. The actual input window ends 62.481 s; no inherited secondary Yield push is generated.

| Raw guard | Actual t s / predecessor | Actual bank mJ | Common R mJ | Raw R+eta mJ | Shaped QP mJ | Packet sampled / received s; age at guard |
|---|---|---:|---:|---:|---:|---|
| human | 61.729 / Track→Brake | 1.965279 | 0.832367 | 1.982367 | 1.155470 | 61.720 / 61.722; 9.0 ms |
| controller | 114.240 / Track→Brake | 64.059734 | 49.236091 | 64.236091 | 64.236091 | 114.230 / 114.233; 10.0 ms |

The E guard at 114.240 s directly dispatches Brake from Track, before any solver-failure fallback; TerminalYield starts 114.361 s and remains latched through 116.861 s. No post-latch transfer, new human input or Track/Recover restart occurs. bE is 64.059734 mJ at the guard, not empty: it has crossed 64.236091 mJ required reserve-plus-margin. That packet was actually received114.233 s, not at the guard. H packet receipt is 61.722 s. See `guard_zooms_final/{H,E}_guard_zoom.png` for actual pre/event nodes, unchanged hard floor0 and separate raw/shaped curves; crossing time is not interpolated.

| Realized accounts / physical checks | Full-run measurement |
|---|---|
| min / final bE,BH | [0.04177487316106987, 0.0011285947154433236] / [0.04708743960254669, 0.008] J |
| Gross actuator positive / returned; net | 19.9235986 / 17.7483671; 2.17523153 J |
| Human gross output / input; signed output | 0.0113374933 / 0.00548202308; 0.00585547024 J |
| Paid E→H / H upper spill / E upper spill | 318 atomic payments / 0.00948011535 J; 0.00362464511 J / 0.768200915 J |
| Credits / max ledger closure | 0.0 J / 1.6697754e-13 J |
| Native max Fn / upper margin | 10.2164802 / 4.78351984 N; hard 15 N unchanged |
| Actual Track XY spans / mean tangent speed | 200.09136 × 200.05381 mm / 20.954043 mm/s |
| Whole-tool edge / workspace margin | 40.842672 / 13.779716 mm, all native saved poses |
| Joint speed / TCP speed / torque utilization | 0.13199206 rad/s / 0.027904517 m/s / 0.17168793 |
| Slew peak | 300 Nm/s; reported−4.26e−13 Nm/s margin is roundoff inside the unchanged numerical tolerance |

Actual H identity is 8 mJ −5.855470 mJ signed work −3.624645 mJ spill +9.480115 mJ payment=8 mJ. Thus paid refill is not signed human work. A cap can spill early assisting input and later outgoing work still costs energy.

| Actual fixed-Yield scope | Horizon s | Entry s | Measured point deflection mm | max positive pH / positive work |
|---|---:|---:|---:|---|
| Yield | 2.13 | 62.37 | 0.22824148 | 0.0 W / 0.0 J |
| TerminalYield | 2.5 | 114.361 | 0.070169313 | 0.0 W / 0.0 J |

These are actual finite observations, including coast; no matched no-human counterfactual was run for either full-run Yield entry. OrdinaryYield retains the final111 ms of the declared primary strong window; TerminalYield is quiet with no active input. The 0.228241 mm /0.070169 mm figures are not new isolated backdrivability proofs and are not the separate matched medium-displacement metric. Prior Stage8 active-compliance evidence remains historical.

## Constant-force tracking / 恒力跟踪

Errors below use aligned actual Fn and actual active controller target, at 1 kHz fast nodes. Track target is10 N. Recover force ramp compares its changing actual target; captured Recover compares 10 N. Approach/Brake/Yield/TerminalYield have no 10 N force-tracking score. Native extrema are reported separately.

| Scope | Samples | Bias N | MAE N | RMS N | Peak absolute N |
|---|---:|---:|---:|---:|---:|
| first 30 s nominal Track | 30001 | 3.455381e-05 | 0.008959022 | 0.009956591 | 0.01432677 |
| weak active Track | 600 | 0.005195854 | 0.005234269 | 0.00546313 | 0.007615844 |
| medium active Track | 400 | -0.3776345 | 0.4022279 | 0.4790429 | 0.7068663 |
| strong active Track | 548 | -0.2284951 | 0.2284951 | 0.2622622 | 0.4244066 |
| Recover_capture | 407 | -0.002657238 | 0.006868176 | 0.007740766 | 0.0126233 |
| Recover_force_ramp | 1200 | -0.1205435 | 0.1431916 | 0.2395239 | 1.003412 |
| Track | 85789 | -0.003020125 | 0.01236396 | 0.04558796 | 3.689825 |
| post_Recover_Track_0 | 47240 | 0.001147869 | 0.009069197 | 0.03019486 | 3.689825 |

Nominal force RMS 0.0099566 N does not summarize the whole run. Enhanced medium RMS 0.479043 N is worse than strict Stage9 medium 0.100865 N; the strong in Track RMS is 0.262262 N. Late pre-E-guard Track error reaches3.689825 N at 114.239 s (Fn6.310175 N); native minimum6.244699 N gives3.755301 N error. It remains inside the unchanged 6–15 N Track band, but force tracking has visibly degraded. No ablation isolates disturbance, finite feedback dynamics and QP contribution.

## Enhanced medium vs strict medium / 中等交互比较

| Quantity | Strict Stage9 medium | Enhanced selected medium |
|---|---|---|
| Actual input duration / native peak norm |0.600 s /0.687588 N |0.400 s /7.773283 N |
| Whole active input RMS norm (aligned 1 kHz) |0.496392 N |5.738 N |
| Applied QP >0.01 Nm / peak |218 ms /0.19371658 Nm |189 ms /0.09569038 Nm |
| Active Track normal-force RMS / peak error |0.100865 N / strict evidence |0.479043 N /0.706866 N |
| Input interpretation |original opposing spring–damper round |mostly lateral linear moving anchor, K400 N/m, D5 Ns/m; opposition1 mm / cross20 mm; follow1 |

During the enhanced matched component’s189 ms qualifying QP/sliding window, the instantaneous reference-tangent force averages−0.38664 N and radial force+7.26734 N. These are moving reference-basis projections during that window. Full readout projections use the fixed world installation basis and the whole pulse; the bases/windows must not be mixed. The reference phase available at installation is at most one tick old; actual point/velocity is fresh. The input record K/D defines this pulse, not the unused inherited medium_strength_scale.

The same-start component pair has 0.189 s of actual QP+true TCP progress (57.318–57.507 s); point norm difference≤0.8026824 mm and cross≤0.7957486 mm. True TCP tangent progress18.745–20.372 mm/s and human input-positive motion63 ms coexist with QP. **The requested 3 mm matched displacement is MISSED**; later Brake displacement is excluded. Full video shows actual pose/reference only, no unmatched ghost.

A larger force norm does not imply a larger QP: projection onto material-point motion and its rate, current balances/thresholds, duration and feasibility matter. These differently directed, timed inputs are not a matched controller ablation. New declared Brake family[.08,.12,.16,.24,.32,.64,1.2,1.6] s is separately recorded; no hard handoff, fixed piY or floor is relaxed.

## Seven-axis boundary evidence / 七轴边界证据

Canonical saved totals: **53 nominal SCREEN, 44 actual APPLIED fixtures, plus 8 SAME_STATE_CANDIDATE_ONLY probes**. Force suite 22 applied +model suite 22 applied =44, with 174944 actual native samples. By task outcome:28 Track complete,9 verified candidate-failure fallbacks,5 raw-guard responses,2 initial unsupported/no dispatch. These are deterministic records with shared baselines, not independent statistical trials. SCREEN and APPLIED cannot be added as closed-loop successes.

| Axis | SCREEN / APPLIED | Concrete measurement and finite conclusion |
|---|---|---|
| Force magnitude / 力幅值 | 10 / 6 | Forearm world+Y declared0/.2/2/5/8/12/16/32 N;2 N nominal+backup passes but solved applied candidate fails native-force endpoint → backup.5/8 N actual peaks attained in separate fallbacks.32 N nominal pass is not an applied envelope. Tool−Z100/500 N stop before peaks at actual 8.356/8.026 N. |
| World direction / 方向 | 17 / 6 | World axes plus 7 fixed task-basis±T/±R/±N/45°screens all open+backup. Four task-basis applied:3Track/1fallback. Oblique2 N:161 QP ms, peak.6 Nm, BH≥7.14396 mJ, Fn RMS.30944 N; radial2 N 33 QP ms. |
| Material point + phase / 位置相位 | 26 / 3 | Four distinct body-fixed known points/generalized maps; two source phases. Tool/intermediate2 N hardLP actuator+geometry conflict is not H-floor conflict. All saved JHᵀdirection vectors and point coordinates arein cases.csv/NUMERIC_APPENDIX.md. |
| Account headroom / 储能裕量 | 0 / 7 | Seven actual bank cases: H1.149/1.151 mJ around raw1.150; E45.460992/45.480992 mJ around raw45.470992. Both below obey E priority. BH=0 initial continuation is unsupported/no command, distinct from historical matrix only1.257 µJ conflict. |
| Wiping speed / 速度 | 0 / 4 | .5/1/1.5× complete 240 ms: Fn RMS.004072/.008504/.106450 N, QP0/15/81 ms.2× completes only 100 ms: hypothetical Brake speed.201407>.2 m/s rejects successor; actual verified fallback Fn≤12.494452 N, BH≥7.049832 mJ. |
| Plant contact model / 接触模型 | 0 / 10 | Friction and native virtual normal stiffness factors.6/.8/1/1.2/1.4:10×240 ms Track. Friction Fn RMS.00850282–.00850683 N (cone weakly excited); stiffness .008667–.008442 N, max debit error4.50855 µJ. Frozen approximate predictor and actual changed native plant are separate. |
| Causal FT sensing / 因果测量 | 0 / 8 | 8 actual 60 ms prefixes, sigma 0/.1/.3/.6 N ×seeds17/29;480 one-tick decisions/1920 native. Fn9.556001–10.518698 N, RMS.0135032–.217392 N, nofallback; fresh past FT age.250 ms. Longer known force pulse/backup retained; not a complete pulse. |

Method: direct on robot material-point force uses deterministic 50/100/50 ms ramp/plateau/release, onset20 ms, intended Track240 ms; world directions remain fixed. Sites are tool sphere_tool(0,0,.137)m, forearm link5(0,.04,.12)m, intermediate link3(0,.045,.2155)m and proximal link2(0,.025,.10)m. The source task phase for new direction cases is2.925869958 rad; T=(−.214053,−.976822,0),R=(−.976822,.214053,0),N=(0,0,1). A second phase and same-world cross-site comparisons are separate saved rows, not a full Cartesian grid.

Actual hard conflict is claimed only with independent original-unit LP/Phase-I. Opposing2 N has feasible hard LP but native endpoint rejection; transverse2 N numerical primal rejection has feasible LP. Assist/intermediate/tool2 N can have actuator+geometry LP conflict. A feasible chosen backup is protection inside its tested input/horizon, not proof that no other policy could succeed or physical impossibility.

Measured mitigations: lowering2× speed to 1.5× completes240 ms with Fn RMS.106450 N vs.671360 N over the2× 100 ms prefix. An abandoned15 ms ramp causes unissued native endpoint15.247474 N rejection (actual13.961454 N protected); the50 ms zero-noise pilot completes60 ms with Fn≤10.036236 N. These are measured physical retimings, not weakened limits. Better derivatives, bounded estimation work, actuator-consistent stop planning and uniform intersample margins remain proposed.

Canonical causal noise excludes noise_v1 (future counter-noise tape available inside proposal) and aborted15 ms noise_causal_v1. The 8gentle cases contain duplicate zero-noise seeds;14non-noise records have12unique parameter conditions. Speed_repro_v1 replaces old4speed_v2 records:all 53 native arrays/events/configs match exactly; frozen-source reruns close the operational reproducibility gap. The historical missing byte freeze is retained, not backfilled. Zero29 and levels shared one Python worker; worker initial archive, not later filesystem snapshot, identifies loaded module version.

## Human-force estimate sensitivity / 人端估计敏感性（仅候选）

Eight same-state probes use an exact57 ms causal replay, source t23.237 s/phase2.938017 rad, true known fH=.2 N world+Y, true pH3.054694 mW. Synthetic current/past force proxy sigma 0/.1/.3/.6 N ×seeds17/29 enters candidate only. All 8 pass original native prefix+successor gate; none is applied, changes physical state or settles banks. Known point/JH remains exact; this is not deployable human force/location estimation.

At sigma .6/seed 29:estimated force.666068 N, estimated pH10.173170 mW, force-rate542.914 N/s, candidate peak correction.2997895 Nm, human HOCBF slack7.902759 W/s, max predicted prefix work error10.073 µJ, hypothetical Fn max11.26049 N. This demonstrates sensitivity, not unknown-force passivity; joint point/Jacobian/force error bounds and conservative work uncertainty margins remain absent. The 8 candidates are excluded from 44 actual fixtures.

## Sources, presentation and remaining gaps / 来源与限制

Track_QP.pdf was locally read (1 page, SHA256 cbb5573378749b0dab08d456bd1437f442247d33fbe3e063c8c7de2e55080405). Its single-H-slack form is not literally the broader two-soft-row sampled instance. The 9-page Nov18 text is the authoritative user transcription attributed to SHA256 51b86ef9c1f60791f37c16ced8fe6a8581b17c507663c89645e5e624e49473fd; receipt of those PDF bytes is not claimed. FOH_Dual_Tank_Derivation_ZH.pdf was not found in the bounded local source audit; its wording/proof is unverified. See theory_crosswalk.md and model_axes_results.md.

Known input and original native future truth replay are oracle components. No deployable contact/force estimator, conservative uncertainty work bound, uniform async margin, continuous intersample certificate, realtime, hardware or injury prevention guarantee is claimed. Both Yield variants use the fixedpolicy and finite observed power condition, not an unrestricted-arbitrary-human theorem.

Video is one uninterrupted actual run,1280×720/20 fps with actual timestamps. Full 1× and explicit0.1× medium clip have1874/1874 and180/180 frames decoded. Actual QP/guard/refill/terminal encoded frames are readable; MP4 hashes are in their metadata. Gold is nominal XY reference height projected to actual TCP, not normal-position reference. Magenta point marker is always visible; arrow only for nonzero raw force on robot, length.30 m/N clamped at.18 m, camera offset(+.1,−.1,+.1)m disclosed. No unmatched ghost or new human window. The green paid E→H value is cumulative historical payment, including earlier rounds; it is not a current transfer during active contact. Only a dated payment-jump annotation indicates a recent actual payment.

## Reproduction and artifacts / 复现与产物

FullA: `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/stage10_enhanced_20261119/enhanced_three_rounds`; compact authoritative `independent_audit_readout.json`,40-check `final_evidence.json`,additional native `independent_native_audit.json`,raw logs/config/commands and frozen executed sources remain there. Native pre-medium 136000 rows are bitwise equal across 7 physical channels to the baseline until57.180 s; later enhanced trajectory is not claimed identical.

Visuals: results/stage10_visuals_20261119/enhanced_final/{KUKA_200mm_10N_enhanced_three_rounds.mp4,KUKA_enhanced_QP_refill_010x.mp4,diagnostic_timeline.png,guard_zooms_final/,encoded_key_frames/}. Component matched plot+CSV: results/stage10_visuals_20261119/selected_probe6/qualifying_window_pose_true_TCP.{png,csv}.

CanonicalC: results/stage10_stress_20261119/force_axes/{grid_v1,applied_5_8N,direction_supplement,independent_audit_with_directions.json}; model_axes/{speed_repro_v1,friction_v1,stiffness_v1,noise_causal_final,human_force_candidate_sensitivity,final_evidence.json}. Full case first failure/LPdiagnostic/native hashes/commands live in those folders.

Authoritative report snapshot: `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/stage10_report_20261119/final_snapshot5`. This directory contains `report_data.json`, `cases.csv`, `seven_axis_summary.{csv,png}`, `NUMERIC_APPENDIX.md` and `source_manifest.json`; these are not assumed to live beside the public docs copy. It references large raw logs rather than duplicating them. Reading this report never runs a simulation or optimizer.
```sh
python -m kuka_table_sim.stage10_report_data --out results/NEW_report_snapshot \
  --enhanced results/stage10_enhanced_20261119/enhanced_three_rounds \
  --overlap results/stage10_enhanced_20261119/probe6_analysis_v2/overlap.json
```

Evidence scope: deterministic finite native-substep simulation. The complete continuous run and all reported boundary classes are preserved;the 3 mm matched motion goal remains unmet.
