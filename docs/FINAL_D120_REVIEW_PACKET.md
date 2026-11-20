> **Current FINAL status — movie v2: 2/2 independent review scopes PASS.** Control/causal Round 1 and Halley's saved final encoded-media Round 2 both PASS for MP4 SHA **`53410a0bd8bfb3bef2c1bf2f7c4b4567965a01110ff1fc78189075520f65d127`**. Final unchanged-export, receipt, frame/source and native bindings are rehashed and verified; native audit remains **52/52 PASS**. No remaining findings or required fixes. The preparation and in-progress text below is preserved history; the final completion appendix at the end supersedes its pending states. v1 artifacts and the native audit remain unchanged.

# D120 short-hold final-review packet — preparation only

**Status: PENDING. Completed final movie-SHA review cycles: 0/2. No final native PASS or encoding approval is issued by this document.**

Prepared in C cwd `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`, branch `track/compliance`. Only static source/freeze references were read for preparation. Live mission records are not treated as closed evidence. Pilot and failed V1 reviews are background; neither counts as final QA.

## Candidate and closure gate

| Binding | Expected / pending value |
|---|---|
| ON root | `results/track-compliance/outputs/force_field_v1/advisor_three_pushes/selected_D120_ON_v2_short_hold` |
| OFF root | Same parent, `selected_D120_OFF_v2_short_hold` |
| Runner / field | V2; weight 1, gain 0.1, original deadband/full-activation/target cap |
| OFF-only observation exception | Explicit maximum_s=4.5; otherwise same config/episode names/push recipe, apart from field enable and original-admission path |
| Freeze | `SELECTED_D120_SHORT_HOLD_SOURCE_FREEZE.json`, SHA-256 `daa710150bd9cedbba3a4bb88ceab1bfb51dce17f6d080ed608deefc0768eaf0` |
| Audit code | `scripts/audit_c_advisor_native.py`, prepared SHA-256 `63ec8663ced25cb9c067bffafd1aeadd2448d8e709dc25e6ebf2bfbaa17bb236` |
| Closed ON/OFF engine result and summary | PENDING verification |
| Final native audit path / SHA / status | PENDING |
| Encoded MP4 absolute path / bytes / SHA-256 | PENDING creation |

Wait for complete parseable `engine_result.json` and matching terminal summary/checkpoint before final readback. Final PASS additionally requires no recorded execution failure, all intended windows/recovery coverage, and consistent native/tick lengths. Readback hashes must remain unchanged through the audit. A partial live JSON read is a write race and is retried; a stable closed runtime failure remains FAIL. Missing/in-progress data cannot become final PASS. Historical full-lap/terminal-E `summary.passed` or `complete_continuous_pass` flags do not replace the agreed finite protocol's actual checks.

Recheck all 158 runtime files, frozen SOURCE, original model/admission inputs, archived runner/host SHA, exact original generated-engine AST, and declared recipes/config. Capture hashes of all read artifacts, including engine/summary, events, attempts, receipts, initial state, actual snapshots and generated source. Renderer-required keys are exactly `run/physical_log.npz`, `run/ticks.json`, `run/inputs.json`, `run/config.json`, `native_model.mjb`. Keep the absolute `run_root` in the audit. A native audit PASS permits encoding only; it does not complete a movie review.

After closure only, run into a new output directory:

```sh
PYTHONDONTWRITEBYTECODE=1 /Users/carl/code/contactPassivity/.venv/bin/python -B \
  scripts/audit_c_advisor_native.py \
  --run-root results/track-compliance/outputs/force_field_v1/advisor_three_pushes/selected_D120_ON_v2_short_hold \
  --matched-off-root results/track-compliance/outputs/force_field_v1/advisor_three_pushes/selected_D120_OFF_v2_short_hold \
  --expected-weight 1 --expected-gain-m-s-N 0.1 \
  --matched-off-maximum-s 4.5 --post-track-min-s 1 \
  --out results/track-compliance/outputs/force_field_v1/advisor_three_pushes/audits/selected_D120_ON_v2_short_hold_native_01
```

The directory name is reserved here as an example; if it already exists, select a new name. Never overwrite earlier audits.

## A. Actual first cause and dispatch chronology

Fill every row with actual fast/native indices, timestamp, supervisor mode, scheduled phase, policy mode, actual banks/force and supporting event ID. Distinguish supervisor mode from the internal task phase (`slide/search/...`).

| Milestone | Actual evidence |
|---|---|
| Third admission and first force source | PENDING: receipt, source H, previous release/dwell, source snapshot/program binding |
| Last Track source | PENDING: H/E, raw thresholds, shaped theta, reserve packet order/sample/delivery/age |
| First actual departure from Track | PENDING: must be human Brake during third, raw H gap <=0, positive E gap, prior Track gap >0 |
| Any unavoidable pending commands | PENDING: count, actual held commands and their prior preparation; no new QP |
| Scheduled Delay | PENDING: actual duration and torque; test equality with prior held command rather than assume it |
| First physical scheduled Brake | PENDING: timestamp, actual tau/ctrl, certified dispatch, no fresh QP |
| First actual strict Yield | PENDING: timestamp, speed, pH, verified entry and finite coverage |
| Recovery preparation / first restoration transaction | PENDING: actual event/receipt, accounts and eligibility |
| Full H / actual Recover / measured Track handoff | PENDING: distinct timestamps, events and source states |
| Settled recovered Track end / final native endpoint | PENDING: actual coverage >=1 s and final close |

Inspect earlier attempts/events: unexecuted queue shortening at an unchanged source is not an actual fallback; an earlier executed unguarded/candidate-fault/expiry/controller Brake invalidates human-first cause. Read the actual Brake duration from scheduled command rows and Yield entry; cross-check the selected certificate, never infer duration from a pilot or trial list. Preserve the full sequence and ensure no gaps/resets/splicing.

## B. Third-source H work versus reserve movement

Use native source banks, `B_H_start`, and the delivered paired raw reserve, not post-step H or shaped QP theta. Let s be actual third onset and g first actual human-guard source. All quantities below remain PENDING until closed readback.

| Quantity | Result |
|---|---|
| H_s, H_g; R_s, R_g; eta_H | PENDING, raw J plus displayed mJ |
| G_s=H_s−R_s−eta; G_g=H_g−R_g−eta | PENDING |
| Positive outgoing work W_out; incoming work W_in | PENDING, sums of actual ±pH times native dt |
| Signed W_net=W_out−W_in; H spill; genuine paid transfer | PENDING |
| Measured H depletion H_s−H_g | PENDING |
| Accepted reserve movement R_g−R_s | PENDING, signed, with packet timestamps/ages |
| Independent account/gap closure residuals | PENDING |

For an interval between source boundaries after their transactions:

`H_g = H_s − W_net − spill_H + paid`  
`G_s − G_g = W_out − W_in + spill_H − paid + (R_g−R_s)`

Exclude payment at s because it is already in the source bank; include payment at g. Verify this convention against receipts. Report the contributions separately so an increased reserve alone is not mislabeled outgoing work. Demonstrate actual outgoing work and H depletion, positive H above its floor, and the genuine raw crossing `H_g <= R_g+1.15mJ`. A human guard does not require H=0. Do not credit predicted outgoing work, an unexecuted continuation or a nominal counterfactual.

## C. Separate HOCBF diagnostics from first-cause evidence

Provide guard-neighbor rows, preferably ±10 fast ticks: actual H/raw theta/R, shaped theta, pH, nominal `dpH+8pH`, saved `AH*actual_delta`, executed affine LHS, `16*(H−thetaQP)`, L1 optimum, human/controller slack and lex budget, field activation/weight, actual correction, Fn and internal phase. Use actual torque minus saved represented nominal. Mark QP quantities unavailable where no QP ran; do not carry old values into Brake.

Compute `psi=4*(H−thetaQP)−pH` and forward native `dpH=(pH[i+4]−pH[i])/0.001` where valid, separately from saved affine predictions. Compare the model/native derivative and raw/shaped threshold gaps. Zero L1 optimum or a tight approximate row is not a native invariance theorem. Raw guard, bank closure and actual mode/event order establish first cause; HOCBF diagnostics explain shaping/model behavior. Full hard matrices/duals/IIS and regenerated stencils are unavailable unless explicitly archived; no formal guarantee is inferred.

## D. Physical quality by actual mode/window

Fill separate rows for baseline, weak, medium, third Track-to-guard, guard/Delay, physical Brake, Yield, Recover and recovered Track. Include exact interval endpoints and sample counts, source/end Fn minima/maxima, >15 N durations, time below 5/1 N, longest low-force interval, internal phase counts and first offending sample if any. Keep Track-only contact-quality loss distinct from lower Fn after force control is suspended in Brake/Yield. Preserve the existing all-mode upper-force and hard physical checks.

Verify original model amplitude bounds, 1 ms slew `[300,300,250,250,200,150,150]`, held torque/ctrl identity, joint speed 2 rad/s, joint-limit margin 0.01 rad, original TCP workspace and 0.2 m/s TCP speed; q/end-q and reference continuity; native contacts/execution marks; fullraw TCP/material-point FK and gap. The field's 0.04 m/s target cap is not a hard material-point velocity limit. Apply existing tolerances unchanged.

Revalidate the declared CompositeHand at every actual t/point/velocity, and central active-field config/sample/objective against actual represented commands. Weak must remain negligible; medium requires actual meaningful field commands and matched OFF improvement on explicitly labeled own-active/common-Track intersections. Use the exact central smootherstep*tanh target and OFF's own force; report signed travel and exact fixed-axis endpoints separately.

## E. Backup, genuine restoration and recovery

Record measured maximum E/H debit from guard through Yield entry against the paired delivered reserve, actual Delay/pending/Brake commands, stopped entry speed, strict Yield outgoing-power maximum, finite certificate horizon and every installed successor. Check release+dwell/recovery eligibility before coverage expires; do not reuse V1's timeline. Verify no fresh Brake/Yield QP and no terminal latch or hidden restart.

Reconcile all local, boundary and global E/H ledgers, paid receipts, bank floors/caps and min banks. Raw cT already includes committed credit jumps; never add receipts again. Show exact before/after banks and actual incoming/outgoing work, gravity settlement, credits, spills and paid E→H for guard→Recover. Natural restoration, genuine paid transfer or both may qualify only when they close those accounts and satisfy original H-cap/dwell/verified-Recover requirements. Rising H without reconciled funding fails. Incoming robot/settled gravitational work restores E; H rises only through its incoming port work or an accounted transfer.

Actual restoration and actual Recover are distinct from planned funding/capture feasibility. Require measured Recover→Track handoff, then **at least 1 s** of actual contiguous Track, Fn 5–15 N, >0.01 rad reference advance and >1 mm TCP path. At the native grid this requires at least 4,000 intervals. Track labels or a still frame alone do not establish resumed wiping.

## F. Final MP4 binding and two review cycles

| Review component | Status / immutable binding |
|---|---|
| Closed native/control/causal evidence | PENDING: native audit path/SHA, run-root, complete raw hash set, exact source/model/config/recipe bindings |
| Round 1 encoded control/physics review | PENDING: reviewer/context, date, exact MP4 absolute path, bytes/SHA, frame manifest SHA, findings and decision |
| Round 2 independent encoded review | PENDING: same exact MP4 SHA and native hash set, separate findings and decision |
| Final rehash after reviews | PENDING: MP4 bytes/SHA and audit/raw/frame-manifest hashes unchanged |

After native PASS and encoding, compute the **actual encoded MP4 SHA-256**, size, duration/frame count and frame/sidecar manifest hashes. Bind both review receipts to that exact file and native audit, not an intended filename, preview or prior encode. Decode/read back the encoded file and assess actual onset/guard/Delay/Brake/Yield/refill/Recover/Track chronology; force/point/direction/pH signs; raw versus shaped thresholds; current bank versus credited totals; continuous reference and pose; sustained post-recovery motion. Overlays and labels must derive from exact actual source rows, not future credit or unexecuted plans.

The native portion of Round 1 may precede encoding, but Round 1 is not complete until its encoded-film review is bound to the exact MP4 SHA. Round 2 must bind to the same SHA. Any changed MP4 requires new movie binding and review; changed raw/config/model/source invalidates corresponding native evidence. Preserve superseded receipts and audits. No final PASS is inferred from the present template, earlier pilot or failed V1.

## Actual receipt appendix — movie v2 after caption fix

This appendix records actual readback/review and preserves the preparation text and earlier reports/receipts. Asserted same C cwd/branch. No new dynamics, controller runs or controller/policy changes. `S` is `/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/force_field_v1/advisor_three_pushes`; the encoded-review directories below are under `S/audits/selected_D120_ON_v2_short_hold_native_01`.

| Scope | Actual status and immutable binding |
|---|---|
| Closed native/control/ledger audit | **52/52 PASS**, no failed/pending checks; `audit.json`, SHA `06d8a0ad53e678de14070539f644a4a7f07e7d54be42fadd3c3f8b7283c0766d` |
| Old v1 Round 1 | **PASS preserved**; MP4 SHA `6f1eb85084bb121f0d0a705758d1b140822660b1058044921923b6a106b67849`; `encoded_round1_01/ROUND1_RECEIPT.json`, SHA `39d5d16b2e8a885331ef1b1b97f96a560ac9fa3ab480b4f82a3b8e838a4aaa16` |
| Old v1 Round 2 initial review | The coordinating C agent read Halley's saved v1 `INITIAL_REVIEW.json`: **PASS**, optional LOW C2-P01 caption ambiguity. Historical; this is not a v2 final review. |
| Review → fix | Exactly one archived renderer line changed: “First scheduled Brake: … (saved)” → “Recorded physical Brake onset: …”. Source/config/recipe/time/geometry/frame-map bindings unchanged. |
| **New v2 MP4** | **`S/videos/C_advisor_three_pushes_v2.mp4`**, **9,334,292 bytes**; SHA **`53410a0bd8bfb3bef2c1bf2f7c4b4567965a01110ff1fc78189075520f65d127`** |
| Archived v2 renderer | SHA `7a9b18e7de2d5b1841d3de3244f2ed46f9f36aa367a42312c1889c2f2a823634`; complete one-line diff saved in new review directory |
| **v2 Round 1 post-fix** | **PASS**, no blocking findings; `encoded_round1_v2_postfix_01/ROUND1_RECEIPT.json`, SHA **`9307879177019d7066cafa514a5185c27e0b1942c6b06539f277396395d8bb3a`** |
| Copyable v2 control/causal report | [SELECTED_D120_ON_V2_SHORT_HOLD_MOVIE_V2_ROUND1_REVIEW.md](SELECTED_D120_ON_V2_SHORT_HOLD_MOVIE_V2_ROUND1_REVIEW.md); SHA `f3087fb96c8732a20f9d059ed5d9cb248d9157565e1a0d7f5536f407350ed1f8` |
| v2 Round 2 source-map binding | **PASS per coordinating C agent**; distinct from its ongoing final full-media review |
| **v2 Round 2 final full-media report** | **PENDING**; source-map PASS does not complete the final review |
| Final unchanged-export rehash after both final reviews | **PENDING** final Round 2 notification and saved report; changed MP4 bytes require another binding/review |

**Completed v2 review scopes: 1/2. No overall final 2/2 PASS yet.** The native audit/core MANIFEST and all old reviews/receipts remain unchanged. The original preparation packet's pre-append SHA is `a509cfb89498de3e8bee13ee4850b55d8edd2a2e771ef083e20c96c825e25cac`.

Independent v2 full decode succeeds: **1,029 frames, 1920×1080, 30 fps, 34.3 s**. All 1,029 frame records agree with actual native/tick evidence. Frame JSON and CSV are byte identical to v1, SHA `36b84d9a4c8dcb46fce8b96cc5d09ce48fcc49b15ac7e83cd3dc68d2323ab287` / `8864f3abc4bc6c78b3ff4d806cc67530a3daec8427cd02abd85e8eff9ebaeec0`. Rehashed **34 ON files, 26 OFF files and 158 runtime modules**, all unchanged. **27 independently decoded v2 frames were visually reviewed**; six actual caption crops confirm the repair.

Exact source/frame mapping remains: initial native source **23.180→0**; medium onset **25.981→115**, actual force peak **26.17125→144**, release end **26.881→252**; third onset **29.181→322**; first human guard/Delay **32.298→584**, first physical Brake **32.299→585**, Yield **32.539→630**, paid full-H Recover **35.579→743**, measured Track handoff **38.179→783**, remaining scheduled connector becomes Track **38.316→788**; last source **46.31575→1028**, final native interval endpoint **46.316**. Exact video times and nonexact payment/recontact display offsets are preserved in the new report and `EVENT_FRAME_MAP.csv`.

Actual native conclusions remain supported: third outgoing work **6.787085567 mJ** versus reserve growth **0.063320727 mJ**; raw human crossing at positive H and positive E guard margin; actual finite backup within delivered reserves; healthy preguard Track Fn versus intentional zero Fn in Brake/Yield; reconciled paid E→H restoration; actual Recover recontact and ≥1 s settled resumed Track. Actual slew caps are reached; measured jerk has no configured acceptance bound. Full affine active-set/IIS, complete reference/integration-state telemetry and robust invariance guarantees remain unavailable. The v2 report retains these coverage limits explicitly.

## Final completion — saved v2 reviews and unchanged-export rehash

**FINAL PASS: 2/2 independent review scopes completed for the same actual v2 MP4.** Both actual saved decisions were read and checked, including Halley's final JSON/Markdown, finding closure and report hashes. Final export/receipt/native/source rehash succeeded after both final reviews existed. Earlier pending rows above and pending-state text inside the preserved immutable Round 1 receipt describe earlier stages; they are not the current acceptance state.

| Final binding | Verified actual result |
|---|---|
| **Final reviewed MP4** | **`S/videos/C_advisor_three_pushes_v2.mp4`**, **9,334,292 bytes**, **SHA `53410a0bd8bfb3bef2c1bf2f7c4b4567965a01110ff1fc78189075520f65d127`** |
| Round 1 control/causal after fix | **PASS**; `S/audits/selected_D120_ON_v2_short_hold_native_01/encoded_round1_v2_postfix_01/ROUND1_RECEIPT.json`, SHA `9307879177019d7066cafa514a5185c27e0b1942c6b06539f277396395d8bb3a` |
| Round 1 report | [Actual v2 control/causal report](SELECTED_D120_ON_V2_SHORT_HOLD_MOVIE_V2_ROUND1_REVIEW.md), SHA `f3087fb96c8732a20f9d059ed5d9cb248d9157565e1a0d7f5536f407350ed1f8` |
| Round 2 final encoded-media receipt | **PASS**, `POST_FIX_V2_FINAL`; `S/audits/C_advisor_three_pushes_v2_encoded_round2_postfix_01/FINAL_RECEIPT.json`, SHA **`8987605a6665ec08987c391b543f536a47963480a6f29c7ea264a1c7a16df6ba`** |
| Round 2 final review JSON | `S/audits/C_advisor_three_pushes_v2_encoded_round2_postfix_01/FINAL_REVIEW.json`, SHA `afa9554d38ba7ab6df15c3e27d56c19a9ea8fcc31c67b405d174c38beb5dd69a` |
| Round 2 final report | [Halley's actual final v2 encoded-media review](track_compliance_force_field/advisor_three_pushes/FINAL_ENCODED_REVIEW_ROUND2_V2.md), SHA `c965e4e4c07eda8b9a5e4d45d1ca437396ec6b67c2fb683f76393a6097629bfe` |
| Finding closure | **C2-P01 RESOLVED**, no remaining findings or required fixes; `S/audits/C_advisor_three_pushes_v2_encoded_round2_postfix_01/FINDINGS_CLOSURE.json`, SHA `129b14b6e18ba33559335ec9e95c49a8bc9742e7bd5d89d667f9aa52c8cd5a29` |
| **Final unchanged-export rehash receipt** | **PASS**; `S/audits/selected_D120_ON_v2_short_hold_native_01/FINAL_V2_TWO_REVIEW_REHASH_01.json`, SHA **`c9f6d7885634683d8d43d1feed93dc43d8d7e875db18bf4ae66c0a1ec537ac32`** |
| Native audit | **52/52 PASS**, unchanged SHA `06d8a0ad53e678de14070539f644a4a7f07e7d54be42fadd3c3f8b7283c0766d`; every original core-MANIFEST-bound audit artifact verified unchanged |
| Final source/receipt stability | **34 ON files, 26 OFF files, 158 runtime modules**, renderer snapshot bindings, original freeze, frame JSON/CSV, both final reports/receipts and MP4 agree with their hashes |
| Preserved history | v1 MP4 SHA `6f1eb85084bb121f0d0a705758d1b140822660b1058044921923b6a106b67849` and v1 Round 1 receipt unchanged; Halley's actual v1 `INITIAL_REVIEW.json` was also read and SHA `4088780e4e06584078892f0fd80ce454d9dacb472c11fd542cd7ddf2b32a90e4` verified |

This closes the recorded **review → caption-only fix → actual v2 re-review** sequence. Both v2 reviews independently decoded all 1,029 encoded frames; their stated visual sampling/coverage and native/control limitations remain as recorded. No new behavior, native audit rerun, controller/policy change or guarantee was introduced during final binding. No further reviewer analyses or edits follow this final packet update; local delivery and commit remain with the coordinating C agent.
