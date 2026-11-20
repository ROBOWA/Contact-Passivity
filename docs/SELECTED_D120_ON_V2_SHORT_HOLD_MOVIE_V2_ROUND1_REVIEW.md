# Final movie v2: independent control/causal Round 1 after caption fix

**PASS — no blocking findings.** This is the actual post-fix review of **v2**, not a transfer of the old film's receipt. Native evidence is unchanged and remains 52/52 PASS. **Halley's final v2 Round 2 is pending; overall two-review acceptance is not yet complete.**

Reviewer: same-C independent control/causal reviewer. Asserted cwd `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`, branch `track/compliance`. No new dynamics, replay, integration, behavior runs, installs, controller/source/policy changes, commits or publication. Only existing closed native records, hashes and actual encoded-media readback were used. No unchanged dynamics tests or native audit were rerun.

`S` below is `/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/force_field_v1/advisor_three_pushes`.

| Binding | Actual reviewed artifact |
|---|---|
| **Final candidate MP4** | **`S/videos/C_advisor_three_pushes_v2.mp4`** |
| **MP4 SHA-256** | **`53410a0bd8bfb3bef2c1bf2f7c4b4567965a01110ff1fc78189075520f65d127`** |
| Size / independent full decode | **9,334,292 bytes; 1,029 frames; 1920×1080; 30 fps; 34.3 s; decode succeeds** |
| Archived v2 renderer SHA-256 | `7a9b18e7de2d5b1841d3de3244f2ed46f9f36aa367a42312c1889c2f2a823634` |
| Native audit | `S/audits/selected_D120_ON_v2_short_hold_native_01/audit.json`, **52 PASS, no failed/pending checks** |
| Native audit SHA-256 | `06d8a0ad53e678de14070539f644a4a7f07e7d54be42fadd3c3f8b7283c0766d` |
| Frame JSON SHA-256 | `36b84d9a4c8dcb46fce8b96cc5d09ce48fcc49b15ac7e83cd3dc68d2323ab287` |
| Frame CSV SHA-256 | `8864f3abc4bc6c78b3ff4d806cc67530a3daec8427cd02abd85e8eff9ebaeec0` |
| Native renderer snapshot SHA-256 | `42d5668ff003750d8d7b99f4f1859ed1a1f3da386e12f89914fe4cfe2179a1f3` |
| Fresh ON / matched OFF roots | `S/selected_D120_ON_v2_short_hold` / `S/selected_D120_OFF_v2_short_hold` |
| New independent evidence / receipt | `S/audits/selected_D120_ON_v2_short_hold_native_01/encoded_round1_v2_postfix_01/`, `ROUND1_RECEIPT.json` |

## Change verified and fix observed in encoded pixels

The complete archived v1/v2 renderer comparison has **exactly one changed line**, at line 627. The only substitution is:

```text
First scheduled Brake: t={brake_time:.6f} s (saved)
→ Recorded physical Brake onset: t={brake_time:.6f} s
```

`RENDERER_CAPTION_DIFF.patch` preserves the comparison. All other renderer source is byte equivalent. Source/config/recipe/snapshot/OFF bindings, schedule, scene geometry, frame JSON and frame CSV are identical to v1; both frame files are byte identical. This establishes the declared source change; it does not claim compressed MP4 pixels elsewhere must be bit identical across encodes.

The actual independently decoded v2 frames **584, 585, 630, 743, 783 and 1028** display **“Recorded physical Brake onset: t=32.299000 s”**. The caption is readable and does not overlap the scene, mode badge or telemetry in these samples. Frame 584 independently retains **Brake/Delay**, native t=32.298000 and “Brake pending”; frame 585 retains **Brake/Brake**, native t=32.299000. The retrospective recorded-onset caption no longer calls this an ambiguous “First scheduled” event. It does not assert the physical Brake already executed in the 1 ms Delay sample. The requested optional caption finding **C2-P01 is resolved in this exact v2 file**.

All **34 audited ON files, 26 audited OFF files and 158 frozen runtime modules** were rehashed unchanged. The native audit, original admission/model, full three-push recipe and explicit field **weight 1 / gain 0.1** bindings remain unchanged. OFF maximum_s=4.5 remains solely the declared observation-exit exception. v1's native/control report and encoded receipt remain preserved. No controller identity checks or physical acceptance criteria changed.

## Actual-event and frame binding

All **1,029 frame records** were independently compared again to native/tick rows for timestamp, native interval endpoint, tick association, mode, scheduled phase, guard, policy mode, H source bank, raw threshold, reserve, Fn, pH, actual human force/material point/velocity and represented delta. Discrepancies are zero except Fn roundoff **8.89e−16 N**. Frame sequence, native start/end coverage and CSV indices/modes agree. Actual final successor time is 46.316000 s; the last displayed pre-step source is 46.315750 s, as before.

| Actual event | Native time (s) | Encoded frame (zero based) | Video time (s) |
|---|---:|---:|---:|
| Initial admitted native source | 23.180000 | 0 | 0.000000 |
| Weak onset | 24.681000 | 46 | 1.533333 |
| Medium onset | 25.981000 | 115 | 3.833333 |
| Medium actual force peak | 26.171250 | 144 | 4.800000 |
| Medium release end | 26.881000 | 252 | 8.400000 |
| Third onset | 29.181000 | 322 | 10.733333 |
| **Human first guard / scheduled Delay** | **32.298000000063205** | **584** | **19.466667** |
| **First physical scheduled Brake** | **32.29900000006321** | **585** | **19.500000** |
| Actual strict Yield | 32.539000000064355 | 630 | 21.000000 |
| Full H / actual paid Recover | 35.57900000007887 | 743 | 24.766667 |
| Measured Recover→Track handoff | 38.179000000091285 | 783 | 26.100000 |
| Remaining scheduled connector becomes Track | 38.31600000009194 | 788 | 26.266667 |
| Last displayed source; interval ends 46.316000 | 46.31575000013014 | 1028 | 34.266667 |

These have exact source frames. Other actual milestones retain the explicitly measured sampling offsets: first payment 33.299 s → nearest frame 675 at 33.314 s (+15 ms); first Recover contact 36.4185 s → frame 756 at 36.424 s (+5.5 ms); sustained Fn≥5 N from 37.0695 s → frame 766 at 37.074 s (+4.5 ms). Playback-rate changes are labelled. Adjacent encoded frames 584/585 represent native events only 1 ms apart; video-frame spacing is not native elapsed time. `EVENT_FRAME_MAP.csv` preserves exact actual and displayed indices/times and offsets.

Twenty-seven actual v2 encoded frames were independently decoded **and visually inspected** in five saved contact sheets, including onset, medium gain, preguard, guard, Delay/Brake, Yield, paid funding, Recover approach/contact/slide, measured Track handoff, one-second continuation and final source. Six additional caption crops preserve the repaired text at key phases. Sampled poses, force arrow/body point, force magnitudes, current H/raw guard, intentional zero Fn during stopped Yield, and medium-only ON/OFF inset remain consistent with the native evidence. No new blocking control/causal finding.

## Native conclusions carried by unchanged source evidence

The detailed native physics/source-line analysis remains in [the preserved native/control report](SELECTED_D120_ON_V2_SHORT_HOLD_NATIVE_REVIEW.md). Its old MP4 binding remains historical; **this document and the new receipt supply the v2 binding**. Relevant unchanged quantitative bounds are:

- Human-first guard: H **1.212914432974 mJ ≤ raw 1.213320726611 mJ = R_H 0.063320726611 mJ + eta 1.15 mJ**; E guard gap **+2.887567070214 J**, Fn **9.900930016 N**. Third-source outgoing work/H depletion **6.787085567026 mJ**, reserve growth **0.063320726611 mJ**, with zero incoming work/spill/payment before guard. No earlier executed fallback.
- Actual dispatch: one 1 ms Delay, zero pending task commands, **0.240 s physical Brake**, stopped Yield. Actual H/E backup debits **0.062496711219 mJ / 0.000446331225 J**, below delivered reserves **0.063320726611 mJ / 0.000448424768 J**. Brake/Yield execute saved commands without fresh QPs.
- All Track Fn **9.232184–10.082230 N**, third Track-to-guard **9.756456–9.987812 N**. Fn=0 during deliberate Brake/Yield is retained, separate from healthy Track. Global endpoint Fn peak **10.082596 N**, no >15 N interval. Joint speed peak **0.303603486 rad/s** (<2), minimum joint margin **0.081680100 rad** (≥0.01), TCP speed peak **0.032779232 m/s** (<0.2); original workspace and amplitude checks pass.
- Actual slew caps are **reached** on joints 1,2,3,4,6: peaks **300/300/250/250/150 Nm/s**, during Brake and, for J2/J4, Recover. They are not all inactive. q-end/next-q error is zero; recorded phase and available Track XY-reference continuity pass.
- Full-run finite-difference jerk peak **7850.312919 rad/s³**, J5 at 32.301 s in Brake; Track peak **3280.052804**, Recover peak **1690.395024**. These are diagnostics with no configured jerk acceptance bound, and do not prove absence of oscillation.
- All **92,544 actual native forcing rows** match the declared hand law. **3,790 active-field records** pass central configuration/observation/objective validation; saved soft/lex budgets and actual torque-minus-nominal identities pass. At last Track the human L1 optimum is zero, psi **−0.371472531 mW**, raw/shaped thresholds differ, and actual forward dpH minus model is **+0.001731671 W/s**. The raw guard proof is distinct from an approximate HOCBF row or invariance theorem.
- Weak peak force **0.029210706 N**, QP correction peak **0**. Medium common Track |F|>0.1 N intersection **0.79625 s**: signed force-direction travel **21.907443 vs 5.029067 mm ON/OFF**, exact-central vector target RMS **10.001755 vs 29.433842 mm/s**. Medium has **761 meaningful active-field commands**, actual delta peak **0.432800583 Nm**; the legacy 765 total corrections include four inactive release-tail commands. No OFF third/recovery claim.
- Genuine paid restoration after original no-activity dwell: **229 postguard receipts, 6.849584430032 mJ E→H**, at the original ≤3 mJ/s clock, with full H=8 mJ and actual verified Recover at 35.579 s. Incoming human work in guard→Recover is zero; account changes reconcile without an unexplained deposit. Global E/H cumulative closure maxima **8.22e−14 / 7.81e−17 J**; raw cT already contains actual credit jumps.
- Actual Recover recontact **36.4185 s**, sustained Fn≥5 N from **37.0695 s**, Fn **9.981703597 N** at measured Track handoff **38.179 s**. Thereafter **8.137 s actual continuous Track**, including the required ≥1 s settled contact/wiping with 4,000 native intervals. This is measured recontact and motion, not a mode-label-only recovery.

Coverage remains finite and unchanged: no full archived hard matrices/duals/IIS; no every-tick complete native integration-state reconstruction; saved sensitivities are not rerun; 4,202 ticks lack XY-reference telemetry and full all-phase reference vectors are unavailable; final successor velocity is not separately logged. The actual native-upper advisory is not a force guarantee. The full new-file decode is independent but is not exhaustive perceptual inspection of every frame; Halley's separate v2 full-media review remains required. No robustness/passivity/invariance theorem is asserted.

## Review → fix → review history and acceptance state

v1 Round 1 PASS remains bound to `6f1eb85084bb121f0d0a705758d1b140822660b1058044921923b6a106b67849`, receipt SHA `39d5d16b2e8a885331ef1b1b97f96a560ac9fa3ab480b4f82a3b8e838a4aaa16`. The coordinating C agent read Halley's saved v1 `INITIAL_REVIEW.json` (PASS, with optional LOW C2-P01 caption ambiguity); the creator then changed only that caption and produced a new export. This reviewer independently inspected the new v2 file and the correction. Old receipts are not relabelled as v2 receipts.

**v2 Round 1: PASS for SHA `53410a0bd8bfb3bef2c1bf2f7c4b4567965a01110ff1fc78189075520f65d127`. v2 Round 2: PENDING. Completed v2 review scopes: 1/2.** Rehash after the final Round 2 notification and any further media edits; altered MP4 bytes require another binding/review. The native audit is preserved unchanged.
