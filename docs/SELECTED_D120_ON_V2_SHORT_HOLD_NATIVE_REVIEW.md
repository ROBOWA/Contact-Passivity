# Selected D120 short hold: independent final control and causal review, Round 1

**PASS within the recorded native/control/causal scope. No blocking finding. Round 1 is bound to the encoded MP4 below. Separate Round 2 encoded-media QA and the recheck after any media fixes remain external to this receipt.** This review does not assert a formal invariance, robustness, or uniform backup guarantee.

Reviewer context: independent same-C reviewer, cwd `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`, branch `track/compliance`, asserted again for this review. No new dynamics, controller execution, replay, integration, experiments, installations, source/controller/policy changes, commits or publication. The derivative supplement uses saved velocities and algebra. The native audit uses FK/Jacobians only. Encoded-media checks read the actual MP4.

In the paths below, `S` is the absolute directory `/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/force_field_v1/advisor_three_pushes`; `X` is `S/execution/kuka_table_sim`.

## Immutable evidence and scope

| Artifact | Actual binding |
|---|---|
| Fresh ON | `S/selected_D120_ON_v2_short_hold` |
| Matched OFF | `S/selected_D120_OFF_v2_short_hold` |
| Native audit | `S/audits/selected_D120_ON_v2_short_hold_native_01/audit.json`, **52/52 PASS**, no failed/pending checks |
| Audit SHA-256 | `06d8a0ad53e678de14070539f644a4a7f07e7d54be42fadd3c3f8b7283c0766d` |
| MP4 | `S/videos/C_advisor_three_pushes_review_v1.mp4`, 9,332,902 bytes |
| **Actual MP4 SHA-256** | **`6f1eb85084bb121f0d0a705758d1b140822660b1058044921923b6a106b67849`** |
| Frame map SHA-256 | `36b84d9a4c8dcb46fce8b96cc5d09ce48fcc49b15ac7e83cd3dc68d2323ab287` |
| Frame CSV SHA-256 | `8864f3abc4bc6c78b3ff4d806cc67530a3daec8427cd02abd85e8eff9ebaeec0` |
| Frozen source/recipe manifest SHA-256 | `daa710150bd9cedbba3a4bb88ceab1bfb51dce17f6d080ed608deefc0768eaf0` |
| Checker SHA-256 | `63ec8663ced25cb9c067bffafd1aeadd2448d8e709dc25e6ebf2bfbaa17bb236` |
| Archived renderer SHA-256 | `e469f122f72d9be9b2154ae9487012e8984167639e6c2435f43aef92ec4d74a8` |

All **34 audited ON files, 26 audited OFF files and 158 frozen runtime modules** were rehashed unchanged during encoded binding. The renderer's additional source-file hashes and snapshot identity were independently reconciled. Required native hashes are:

| ON file | SHA-256 |
|---|---|
| `run/physical_log.npz` | `4b0e177eba7771299d723d869f1153a4dfb2d8a655f55f2bced58224b62ea0e3` |
| `run/ticks.json` | `45c1023491022577ac6937d15896bb526d3695d8ff153969501ee39787244344` |
| `run/inputs.json` | `4beaa4e153c54dc09f822a4783f899fc8b28657f67fbf017ae37b54f8c14c604` |
| `run/config.json` | `04082579ff23c97ee7afbc3a675845eebe3812c417597055435098ecb83b342c` |
| `native_model.mjb` | `e000a2f824c8ded27174cfe5015ecd4ba345367ccdf3c7a7d59d75d1ed987d3f` |

The selected fixed field is **weight 1, gain 0.1 m/s/N**, deadband 0.1 N, full activation 1 N and target cap 0.04 m/s. It is an explicitly selected demonstration configuration; source defaults remain 1000/0.01. V2 was used; no V3 pulse. Actual declared hand laws, K/D/anchors/windows/body/local point were reconstructed against **all 92,544 native force rows**, at their actual times and physical points/velocities. No force mismatch. All three independent onset admissions pass. Archived runner/host, generated original engine AST, original admission/model and source hashes pass. OFF differs only by field enable, admission-path representation, and the explicitly declared observational `maximum_s=4.5`; identical full three-push recipe, no claim about an OFF third outcome. OFF covers medium release plus 1.3 s.

The ON record is one continuous 23.136 s history from the original admitted Track state at 23.180 s through 46.316 s: 23,136 fast ticks, four 0.25 ms native intervals each, no gaps/splices/reset, one recovery, no recorded execution failure, no terminal latch. Historical `passed=false` / `complete_continuous_pass=false` remain preserved in the engine output; those old full-lap/terminal-showcase flags do not replace the explicit finite three-push and recovery checks.

## Actual causality and encoded chronology

Frame numbers are zero based. Playback uses the displayed varying native-to-video rate; a video-frame interval is not a native 1 ms interval.

| Event | Actual native time (s) | Encoded frame | Video time (s) |
|---|---:|---:|---:|
| Initial admitted native source | 23.180000 | 0 | 0.000000 |
| Weak onset | 24.681000 | 46 | 1.533333 |
| Medium onset | 25.981000 | 115 | 3.833333 |
| Medium actual force peak | 26.171250 | 144 | 4.800000 |
| Medium release end | 26.881000 | 252 | 8.400000 |
| Third onset | 29.181000 | 322 | 10.733333 |
| **First actual human guard / scheduled Delay** | **32.298000000063205** | **584** | **19.466667** |
| **First physical scheduled Brake** | **32.29900000006321** | **585** | **19.500000** |
| Actual strict Yield | 32.539000000064355 | 630 | 21.000000 |
| Full H / actual Recover | 35.57900000007887 | 743 | 24.766667 |
| Measured Recover→Track handoff | 38.179000000091285 | 783 | 26.100000 |
| Remaining scheduled connector changes Recover→Track | 38.31600000009194 | 788 | 26.266667 |
| Last displayed native source | 46.31575000013014 | 1028 | 34.266667 |
| Final physical interval endpoint | 46.31600000013014 | Last frame's interval end | Film duration 34.3 |

These milestones have exact source frames. The final displayed pose is the last pre-step source, 0.25 ms before the logged final successor; it is not a separately displayed final endpoint pose. The first payment at 33.299 s is not an exact selected frame: nearest frame 675 displays 33.314 s, 15 ms later. First Recover contact at 36.4185 s is nearest frame 756, +5.5 ms; sustained Fn≥5 N at 37.0695 s is nearest frame 766, +4.5 ms. Exact native events remain in the raw records. See `encoded_round1_01/EVENT_FRAME_MAP.csv` for offsets, indices and phases.

At the first actual departure from Track, **B_H_start=1.212914432974 mJ ≤ raw theta_H=1.213320726611 mJ**, with `R_H=0.063320726611 mJ`, `eta_H=1.15 mJ`, gap **−0.406293637 µJ**. E available is **2.903015494982 J**, E guard headroom **+2.887567070214 J**. Actual Fn is **9.900930016 N**. Event `continuous-038769` is `human_guard_brake`; raw source banks/ticks agree. Last Track at 32.297 s has H=1.213414255100 mJ, **+0.093528489 µJ** above the same raw threshold. The final crossing is actual depletion over that millisecond, not a contemporaneous threshold jump. Packet order 917 is 8 ms old at the guard. Earlier unexecuted queue shortening is not an earlier executed Brake or backup failure.

Actual dispatch has **one 1 ms Delay, zero pending task milliseconds, then 0.240 s physical Brake**. The 0.241 s supervisor-Brake interval includes Delay. No fresh QP is executed during Brake/Yield. Block-boundary snapshots labelled first_Brake/first_Yield are not exact mode-entry times. Yield entry `continuous-039546` is stopped: max joint speed **0.000845944 rad/s**; actual Yield maximum outgoing pH **9.4319315e−8 W**, within the existing 1e−7 W tolerance. Measured maximum H backup debit through Yield entry is **0.062496711219 mJ < delivered 0.063320726611 mJ**; E debit **0.000446331225 J < delivered 0.000448424768 J**. This is a measured finite suffix comparison, not a general theorem.

## Spending versus reserve movement; approximate HOCBF

Third input is a stationary, rank-one **K=0, D=120 Ns/m** damper, direction `[-0.6893305476943905,0,-0.7244469587315222]`, ramp/hold/release **0.4/3/0.4 s**. Its peak actual force is 0.572139 N. The named “strong” condition is sustained account expenditure; its peak force is lower than medium's. For nonnegative activity a and projector P, `f_H=−a D P v_H`, so outgoing `p_H=−f_H·v_H=a D ||P v_H||² ≥0`.

From the actual third source to first guard:

| Contribution | Measured value (mJ) |
|---|---:|
| H source → guard | 8.000000000000 → 1.212914432974 |
| Positive outgoing work / actual H depletion | 6.787085567026 |
| Incoming human work, H spill, paid transfer | 0 / 0 / 0 |
| Delivered reserve source → guard | 0 → 0.063320726611 |
| Raw headroom source → guard | 6.850000000000 → −0.000406293637 |
| Total raw-headroom closure | 6.850406293637 |

Thus `H_s−H_g=W_out−W_in+spill−paid` and `G_s−G_g=W_out−W_in+spill−paid+(R_g−R_s)` independently close to **1.22e−17 J**. Work and reserve growth are separately identified. H does not reach zero; the positive reserve threshold is the correct direct guard quantity.

The last Track QP at 32.297 s has shaped theta **1.181160000000 mJ**, below raw theta by **32.160726611 µJ**. Its human row is `dpH+8 pH ≤ 16(H−thetaQP)+sigmaH`:

| Saved / independently computed quantity | Value |
|---|---:|
| Actual pH | 0.500489551 mW |
| Nominal affine LHS | 0.030639802671 W/s |
| Executed affine LHS | 0.000516078082 W/s |
| Primary budget `16(H−thetaQP)` | 0.000516068082 W/s |
| L1 optimum / human slack | 0 / 1e−8 |
| `psi=4(H−thetaQP)−pH` | **−0.371472531 mW** |
| Model executed dpH | −0.003487838326 W/s |
| Actual forward 1 ms dpH | −0.001756167381 W/s |
| Actual forward minus model | **+0.001731670945 W/s** |
| Actual torque correction peak / effective field weight | 0.194265864 Nm / 0.032406189 |

All 2,994 solved active-field strong QPs have zero L1 optimum. The last row is tight at the permitted lex budget, but the native outgoing power declines more slowly than the local model, the inner psi is negative, and raw/shaped thresholds differ. Therefore the ideal continuous zero-slack, common-threshold, initial-psi≥0 barrier argument does not block this observed raw crossing. The forward difference is a measured finite interval, not an exact instantaneous derivative. This explains why primary shaping can coexist with the human guard; first-cause proof remains the raw banks/events/dispatch, rather than a claimed HOCBF theorem.

## Actual quality and physical limits

All windows use actual native rows, with endpoint Fn checked separately. Time below contact thresholds during Brake/Yield/Recover is not attributed to pre-guard Track contact loss.

| Actual mode/window | Source Fn min–max (N) | Endpoint Fn min–max (N) | Time below 1 N |
|---|---:|---:|---:|
| All Track, 17.255 s across both Track portions | 9.232184–10.082230 | 9.232483–10.082596 | 0 |
| Third Track before guard, 3.117 s | 9.756456–9.987812 | 9.756869–9.988290 | 0 |
| Supervisor Brake including Delay, 0.241 s | 0–9.901922 | 0–9.902256 | 0.2195 s |
| Physical scheduled Brake only, 0.240 s | 0–8.913664 | 0–8.907085 | 0.2195 s |
| Yield, 3.040 s | 0–0 | 0–0 | 3.040 s |
| Recover, 2.600 s | 0–10.023094 | 0–10.023475 | 1.10275 s |
| First recovered Track second | 9.981405–9.991481 | 9.981662–9.991693 | 0 |

No source or endpoint Fn exceeds 15 N anywhere. All Track rows are internal `slide`, with zero time below 5 N and no Track contact-quality stop. Fn=0 after deliberate Brake and throughout Yield is actual separation after force control is suspended, and is explicitly retained in the film and tables. The selected native-upper policy is advisory; the independent actual Fn check, not that advisory, establishes the observed upper-force quality.

| Global quantity | Original/configured bound | Actual observed bound |
|---|---|---|
| Torque amplitude, J1…J7 (Nm) | 320,320,176,176,110,40,40 | Peaks 1.726467,54.939892,4.003884,19.594405,0.824841,0.761961,0.000030734 |
| 1 ms torque slew, J1…J7 (Nm/s) | 300,300,250,250,200,150,150 | **300,300,250,250**,172.074195,**150**,0.006938 |
| Joint speed | 2 rad/s | 0.303603486 rad/s |
| Joint distance to mechanical limit | ≥0.01 rad | ≥0.081680100 rad |
| TCP speed | ≤0.2 m/s | ≤0.032779232 m/s |
| TCP workspace (m) | [0.35,−0.35,0.145]…[0.95,0.35,0.35] | [0.428572872,−0.099803300,0.158782343]…[0.628666660,0.057223077,0.159118685] |
| E available / H | ≥0, original caps | Min **2.789233264 J / 1.150415570 mJ**; H cap 8 mJ |

**Slew limits are reached, not all inactive.** At the existing torque-tolerance equivalent of 1e−4 Nm/s, hit counts on J1/J2/J3/J4/J6 are **1/23/4/7/3** fast commands. First hits are the physical Brake command at 32.299 s. J2 and J4 also hit during Recover, last at 36.502/36.500 s respectively; J1/J3/J6 hits are Brake only. Tiny floating representation above 150 does not exceed the original torque tolerance. Actual torques are held identically over each four-substep command; ctrl/tau identity passes. Actual actuator contacts do not reconstruct the optimizer's entire hard active set.

## Continuity, acceleration, jerk and oscillation diagnostics

Native q-end to next q error is **zero**; maximum individual native q step **7.59008715e−5 rad**. Actual q/reference telemetry provides no reset/jump finding. Recorded phase max fast step is **0.000316672191 rad**, within its adjacent-rate bound. All 17,253 adjacent saved Track XY-reference pairs pass, max XY step **2.09439510e−5 m**. **4,202 ticks lack XY reference telemetry**, and force-controlled z is not a complete saved position-reference channel: full reference-vector continuity at every phase cannot independently be asserted.

Acceleration is adjacent source-qvel difference divided by actual native dt, located at the interval midpoint; jerk is adjacent acceleration difference divided by midpoint-time separation. Differences are computed in chronological order before grouping; same-mode statistics exclude transition-spanning stencils and report those separately. They cover 92,543 acceleration and 92,542 jerk stencils. There is **no configured acceleration/jerk/oscillation acceptance limit**, so these are diagnostics, not extra PASS thresholds.

| Mode/scope | Peak absolute acceleration (rad/s²) | Peak absolute jerk (rad/s³) | Absolute jerk, 99th percentile (rad/s³) |
|---|---:|---:|---:|
| Whole native history | 9.431174 | **7850.312919** | 22.553744 |
| Track interior | 9.431174 | 3280.052804 | 23.526265 |
| Brake interior | 4.435109 | **7850.312919** | 912.098521 |
| Yield interior | 0.017196 | 1.366206 | 0.064493 |
| Recover interior | 0.403100 | 1690.395024 | 12.389747 |
| Stencils spanning mode changes | 0.063449 | 9.384989 | 8.705769 |

The global acceleration peak is J3 **−9.431174 rad/s² at 26.098125 s, Track**; global jerk is J5 **+7850.312919 rad/s³ at 32.301 s, supervisor Brake, scheduled Brake**. Track jerk peak is J3 **+3280.052804 at 26.106 s**. Recover jerk peak is J6 **+1690.395024 at 36.4185 s**, at contact reestablishment. These short transients are not evidence for a jerk bound or absence of oscillation. Native extrema, per-joint RMS/peaks, and actual modes/times are in the derivative CSVs.

A descriptive 41-sample (10.25 ms) centered-mean velocity residual has maximum 0.004938625 rad/s globally; same-mode Track maximum 0.003519403, Brake 0.002300134, Recover 0.000485218, Yield 0.000001434 rad/s. Per-mode windows remain within the same contiguous mode. Sign-reversal counts remove |v|≤1e−4 rad/s and do not join disjoint Track portions. These proxies also reflect commanded circular motion/contact transients; they do not prove “no oscillation.” Sampled encoded scenes show continuous pose progression and the deliberate pause/recontact/resumed wipe; exhaustive perceptual motion QA belongs to the separate full-media review.

## Field benefit and genuine restoration

Weak peak human force is **0.029210706 N**, entirely below deadband; actual QP correction peak is **0 Nm**. Medium peak force is **0.972879582 N**, with 796 fresh active-field QPs, **761 meaningful active-field commands** (>0.01 Nm), peak actual delta **0.432800583 Nm**. The legacy 765 nonnegligible medium corrections include four inactive-field release-tail commands; they are not all active-field effects. Across the full run, **3,790 active-field records** are centrally validated for exact config/sample/provenance/time/body/point and represented objective. This number counts field records, not an independently reconstructed count of active hard rows. Saved soft/lex budgets pass; actual torque-minus-saved-nominal matches saved delta exactly for all 17,118 available represented QP commands.

Using each arm's own actual force and the exact central activation-times-tanh target, the matched common Track intersection **|F|>0.1 N, 3,185 native intervals / 0.79625 s** gives signed instantaneous-force-direction travel **ON 21.907443 vs OFF 5.029067 mm** (+16.878376 mm), vector target RMS **10.001755 vs 29.433842 mm/s**. The superseded capped-proportional RMS is not used. Over the full 0.9 s medium window, exact material-point world endpoint displacement is ON **[5.082104,21.050422,4.519205] mm**, OFF **[3.740238,4.175193,0.531462] mm**; fixed common-axis endpoint displacement **21.776085 vs 5.120925 mm**. These differ by definition from signed instantaneous-direction integrals. Saved affine endpoint prediction RMS improves **10.043637→9.954409 mm/s** under actual delta versus nominal; this is a saved local prediction, not another executed counterfactual. OFF actual history supplies the physical comparison. The matched protocol does not imply identical force histories after state divergence.

Release ends at **32.981 s**. First actual payment at **33.299 s** has independent no-human-activity dwell **0.318 s ≥0.3 s**. In the original logic, scheduled human activity is distinct from table contact. All **229 postguard receipts** are Yield, continuation-verified, with before/after ledger amounts; maximum payment **30 µJ per 10 ms** (3 mJ/s), last partial payment **9.584430 µJ**. Total paid E→H is **6.849584430032 mJ**. Original `paid-recover-plan` is installed at 33.298 s; `recovery-successor` and `post-paid-route` at 33.299 s and subsequent genuine payments. Thus recovery coverage is renewed before the original Yield horizon expiry, with no route identity tolerance or controller change.

Guard→Recover reconciliation: H rises from **1.212914432974 to 8 mJ**, with actual positive outgoing human work **0.062498863006 mJ**, incoming human work **0**, H spill **0**, paid transfer **6.849584430032 mJ**. There is no unexplained deposit. E receives **30.874302101 mJ incoming actuator work**, with signed gravity settlement **−28.328657158 mJ**, pays the same **6.849584430 mJ**, and changes by **−4.303939487 mJ**. No task credit is present in this interval. H/E closing residuals are **3.82e−17 / 8.46e−14 J**. Across the full history, raw cT already includes **0.595700452121 J** committed task credit; receipts are not double added. Global E/H cumulative closure maxima are **8.22e−14 / 7.81e−17 J**. Full-run positive outgoing H work is 6.899904268 mJ, incoming work 18.343840872 mJ, and H spill 18.343840872 mJ; contact does not freeze natural incoming port work.

Actual Recover starts at H cap at **35.579 s**, event `continuous-049742`, with Fn=0. Measured contact reappears at **36.4185 s**; Fn≥1 N at **36.49725 s**, Fn≥5 N continuously from **37.0695 s**, Fn≥9 N at **37.386 s**. The actual approach/contact/slide phases contain **3,684/4,800/1,916** native rows. Actual verified handoff `continuous-060689` at **38.179 s** has Fn **9.981703597 N**, with continuous ≥5 N contact for **1.1095 s** beforehand. This is physical contact reestablishment, not a mode-label-only recovery.

Thereafter **8.137 s actual uninterrupted Track** is recorded, Fn **9.981405–10.005849 N**. The required first second has 4,000 actual native intervals, H=8 mJ, phase advance **0.209230071 rad**, actual FK TCP path above 1 mm, and Fn **9.981405–9.991481 N**. The material-point displacement reported elsewhere is not substituted for TCP path. Final available E is **2.947999074280 J**, H **8 mJ**.

## Encoded checks, source evidence and remaining coverage

Independent full decode of the actual file succeeds: **1,029 frames, 1920×1080, 30 fps, 34.3 s**. All 1,029 frame-map rows and CSV indices/times/modes agree with raw native/tick evidence; compared banks, thresholds, reserves, pH, force/point/velocity and delta have zero discrepancy except Fn arithmetic roundoff **8.89e−16 N**. Twenty-eight actual encoded frames were independently decoded; 24 event/transition frames were visually inspected in four saved contact sheets. Observed overlays distinguish human guard/Delay from physical Brake, zero Fn during stopped Yield, full-H Recover, actual Track resumption, and a medium-only OFF inset. No blocking control/causal overlay finding. This review does not claim every frame was perceptually inspected, and does not count the creator's own decode as independent review.

The numerical guard/ordering/formula evidence is in frozen sources: `X/dual_supervisor.py:382` (same-time native balances, delivery, raw E-priority guard before shaping; human dispatch at 439), `X/dual_fast_step.py:45` (original limits), `:295` (hard physical rows and advisory scope), `:328` (approximate current-contact HOCBF), `X/dual_candidate_qp.py:197` (L1 and L2 slack budget, with `f1+lex_tolerance` at 216), `X/force_field.py:63` (central smootherstep/tanh target), `:99` (added objective), `X/spring_hand.py:120` (windowed declared hand), `:199` (local pH derivative), `X/dual_ledger.py:85` (native account settlement), `X/stage9_rounds.py:23` (independent onset gate), `:101` (no-activity paid-transfer gating), and `X/paid_recovery.py:177` (original paid recovery checks). Native source files, archived engine/runner and executed configuration are hash bound; source formulas do not replace actual-row checks.

Coverage limits: final successor q_end is included in workspace/FK, but its velocity is not separately logged. Support-plane gap is for the supported primitive versus tabletop upper plane, not a full finite-box signed collision distance. Every-row integration-state hashes cannot be recreated from q/v logs; independently archived block-head/sparse actual snapshots are checked where available. Saved field sensitivity/finite-difference stencils are not rerun. Full hard affine matrices, dual multipliers, all active-row proofs and a full IIS are not archived; observed actuator contacts and descriptive active-row names do not fill that gap. Actual Fn checking is finite evidence under native-upper advisory. No guarantee outside this recorded run or altered input is inferred.

Supplemental artifacts are preserved under `S/audits/selected_D120_ON_v2_short_hold_native_01/independent_review_01` (metrics; force-by-mode, torque/slew contacts and derivative tables) and `.../encoded_round1_01` (hash/frame binding, independent decode logs, decoded-frame records, event/frame CSV, visual contact sheets and Round 1 receipt). The native audit and earlier planning/pilot/failed-run reports are not overwritten. This completes **Round 1 control/causal review for this exact MP4 SHA**. A changed MP4 requires a new binding/review; Round 2 and the final unchanged-export rehash must be recorded separately.
