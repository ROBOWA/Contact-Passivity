# Selected D120 ON v1: closed-run failure localization

**Result: FAIL. The finite certified Yield suffix is exhausted at 35.039 s before the declared human window permits recovery. The next actual fast tick verifies a stale last-node reference and halts with `forecast route state/time mismatch`. No encoding or final movie review is authorized by this result.**

Read-only inspection in `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`, branch `track/compliance`. Source, controller, supervisor, guards, inputs and failed raw data were not modified. No dynamics/replay or new input run was executed. The closed native [audit](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/audits/selected_D120_ON_v1_closed_failure_01/audit.json) uses weight 1, gain 0.1 and matched OFF maximum_s=4.5 and returns **FAIL**.

Run root: `results/track-compliance/outputs/force_field_v1/advisor_three_pushes/selected_D120_ON_v1`. Engine result, summary and checkpoint are complete, stable and agree on final mode Halted, failure text and endpoint 35.03900000007629 s. This is independent of the earlier partial live JSON read race.

## Actual chronology and finite horizon

| Actual event | Time, s | Certificate index |
|---|---:|---:|
| Last accepted Track prefix starts | 32.290000000063166 | 0 |
| Human-first Brake / scheduled Delay | 32.298000000063205 | 8 |
| First physical Brake | 32.29900000006321 | 9 |
| First actual strict Yield | 32.539000000064355 | 249 |
| Last actual fixed-Yield command source | 35.03800000007629 | 2748 |
| Final native command endpoint / Halted event | 35.03900000007629 | exhausted cursor 2749 |

The actual Brake is **240 ms**, followed by exactly **2,500 Yield ticks**. `brake_search.json` records the accepted original 0.24 s candidate at 32.290 with eight queued Track steps; `entry_Yield.json`, raw ticks and event `continuous-039546` independently agree on Yield entry at **32.539 s**, not 33.499 s. The route consists of 8 Track + 1 Delay + 240 Brake + 2,500 Yield commands = 2,749 commands. Yield's configured 2.5 s is therefore fully consumed at 35.039 s.

The final block begins at 34.998 s and commits only the remaining **41** commands. The final saved node is `forecast-route-2748`; no successor installation follows the block:

- `continuous-047566`: continuation installed at 35.03800000007629, ID `forecast-route-2748`.
- `continuous-047568`: its final verified fixed-Yield dispatch, valid through 35.039000000076285.
- `continuous-047569`: actual balance sample at 35.03900000007629, E available **2.905561139923 J**, H **1.150415567564 mJ**, no floor crossing, previous positive human work zero.
- `continuous-047570`: `halted_failed_fixture` at that same endpoint, failure `forecast route state/time mismatch`.

There are 47,436 native intervals and 11,859 executed fast rows. No physical command at the failing 35.039 s guard node is logged or implied.

## Exact source path to rejection

1. [continuous_demo.py:313](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/continuous_demo.py#L313): `suffix_chunk` caps count to `len(cert.commands)-cursor`. After the final commit, line 322 creates a successor only when `cursor<len(cert.commands)`; otherwise it returns `ref=None`. The manager retains the last preflight node's continuation.
2. [demo_supervision.py:133](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/demo_supervision.py#L133): preflight installs the exact forecast-node ref for every command. Thus the retained ref describes snapshot/node **2748 at 35.038 s**, not the post-command endpoint.
3. [stage9_study.py:278](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/stage9_study.py#L278): the next actual `fast_tick` runs before recovery eligibility (280) and before the explicit `remaining==0` check (523–524).
4. [dual_supervisor.py:442](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/dual_supervisor.py#L442): Yield calls `_dispatch`; [line 343](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/dual_supervisor.py#L343) verifies the retained ref and halts on its returned failure.
5. [demo_supervision.py:68](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/demo_supervision.py#L68) checks actual signature, ref signature and snapshot time. The stale node's time differs from actual now by **1 ms**, exceeding the explicit **1e-8 s** tolerance. This independently determines rejection. It is not merely the ~7e-15 s floating difference between last `valid_through` and the endpoint.

Full final integration-state and ref-signature strings are not exported, so their individual comparisons cannot be independently reconstructed from q/v alone. The exported node/time evidence establishes the failing time predicate without that reconstruction. `snapshot_signature` includes the full native state, bank coordinates and previous torque ([dual_fast_step.py:30](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/dual_fast_step.py#L30)); unchanged banks or nearly stationary q do not make the old source ref current. No earlier native/model identity or mutable-proof error is reported, and the closed audit verifies continuity, native execution, field/hand identities and ledger closure throughout the executed prefix.

## Why recovery never replaces the finite route

Original input ends at **35.981 s**; no-contact dwell is **0.3 s**. Recovery requires both actual dwell readiness and all known episodes ended ([stage9_study.py:280](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/stage9_study.py#L280)). A stopped damper can exert virtually zero force while its declared contact window remains active. Earliest nominal dwell completion is **36.281 s**, already **1.242 s after** this route's endpoint. Funding audits are empty and no Recover event occurs. The apparent per-tick continuation installations merely advance within the same finite certificate; they do not renew its horizon.

The native audit confirms human-first guard with healthy prior Track contact, actual Brake/stopped Yield, backup debit within delivered reserves, native physical/account identities and matched medium gain. The result still fails for recorded execution failure, incomplete third input coverage, missing legitimate restoration/Recover and missing post-recovery wiping. All three pushes were admitted; the `three_admitted_pushes` gate additionally requires complete actual windows and therefore fails on the truncated strong window. Neither this passing prefix evidence nor good banks can override the closed-run failure.

## Input-only candidate assessment

Shortening hold 6→3 s is causally directed at this timing conflict. On the old onset clock, release begins **32.581 s**, ends **32.981 s**, and dwell can complete at **33.281 s**, before the old 35.039 s endpoint. Release would occur **during** the actual Yield period, not before its 32.539 s entry. This permits earlier recovery preparation in principle; it is not an executed result or guarantee.

The direct hand law is unchanged before the earlier release begins. Nevertheless future hand timing participates in backup reserves, route identity and planning, so old guard time and the exact physical prefix must not be assumed unchanged. A new input-only run must independently retain human-first guard, physical limits, complete backup, genuine restoration and actual recovery. No protection or controller change is proposed here, and no rerun was launched by this review.

### Independent short-hold timing cross-check

The later `FINITE_YIELD_HORIZON_DIAGNOSIS.json` agrees with the independent raw-event/source analysis above. Recomputing from actual Yield entry, configured horizon and recorded input window gives old eligibility **1.242 s too late**. The chosen hold-3 timing gives **1.758 s nominal eligibility margin** before the old endpoint. These are arithmetic comparisons on V1's clock, not predictions of the new run.

**No identity or time-tolerance change is needed.** The stale reference is one full fast tick old (1 ms versus the original 1e-8 s check), and no next dispatchable certificate command exists at exhausted cursor 2749. Nominal Yield-entry+2.5 s differs from the final logged horizon by only 1.2e-11 s, already below that tolerance. Relaxing equality would not create valid future coverage. Earlier original recovery preparation is the intended way to obtain a new verified route while the existing one still covers the actual source.

I verified `SELECTED_D120_SHORT_HOLD_SOURCE_FREEZE.json`: all 158 runtime hashes, SOURCE manifest, original input hashes, V2 runner and host are unchanged; both new recipe hashes match. Compared with each corresponding V1 recipe, the only executable recipe parameter change is `strong.hold_s: 6→3` (label/description metadata also change). Weight 1/gain 0.1, all three episode names, axis, damping, ramps, guards, limits and declared ON/OFF observation bounds are retained. Freeze SHA-256: `daa710150bd9cedbba3a4bb88ceab1bfb51dce17f6d080ed608deefc0768eaf0`. Diagnosis SHA-256: `2f46d817193bba0b8650ea7bfe46a51054b8ecf31105afa3ee7b4ebebc3e0bed`.

V1 remains FAIL. The new short-hold mission's native guard, complete recovery and final export await their own closed-record review. No V2 recovery or movie-SHA result is inferred here.

## Immutable bindings

All 158 runtime source hashes still match `SELECTED_D120_SOURCE_FREEZE.json`. Relative to the run root:

| Artifact | SHA-256 |
|---|---|
| engine_result.json and run/summary.json | `71bcba5be628937a4526758da1973cb734612d04cf7a3c14def387a54a854c6e` |
| run/physical_log.npz | `c058e314cb259a50c5003b08e49f91b907a271ab9465fac48e902874d6c112b5` |
| run/ticks.json | `82127c2f0be0a3e98ef7744b90b25e152a1d4cb42563eccd55d961c5b0f6414c` |
| run/events.json | `cfaf33f7cc522f73b6975867522e10dbdec343699cdb57faf8713b30c7dcf8b5` |
| run/blocks.json | `a6f5e3f8a231f891eba78b8258d6e357cc25893d1a599e0845643377566df5b6` |
| run/brake_search.json | `4a244660eb3f32e2f0ac37f859a87c0dd871d64944ff00fde33f3b47516182f1` |

Failed evidence is preserved. Native audit is FAIL; no encoding was performed by this review, and neither final movie-SHA review cycle is completed.
