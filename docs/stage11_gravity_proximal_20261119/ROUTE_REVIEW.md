# Stage11 independent accounting-route review

Reviewed source checkpoint: `da70cb15d2445e77ee5ff0261592dc7e36172cef`, followed by
the narrow legacy-fixture refusal and two tests described below. This was a
source/route review while the separate continuous run was executing. No new
continuous simulation, accepted-artifact changes, or controller retuning were
performed for this review.

## Findings

No operative whole-actuator-power E guard, prefix, successor, or cached-tail
settlement was found in the supported Stage11 runner. The old default remains
`actuator_work`; new accounting is opt-in. Physical actuator power and human
port power retain their original meanings and physical dynamics.

| Route | Source location | Reviewed behavior |
|---|---|---|
| Actual ledger | `dual_ledger.py:69`, `:225`, `:239` | Signed native potential endpoint difference is required in gravity mode, combined exactly once with the same-step actual actuator work before upper spill. No lower clipping. H settlement is independent. |
| Model support | `dual_ledger.py:147`, `:153`, `:165`, `:173` | Actual conservative potential is model-specific. Private endpoint FK avoids stale post-step body positions. Disabled gravity and automatic body gravcomp are refused in this opt-in scope. |
| Original/predictive fast replay | `dual_fast_step.py:149`, `:176`, `:186` | Both use their own model and exact native endpoint potential differences. Their physical work, force and trajectories are unchanged by account-coordinate selection. |
| QP soft E row and hard FD prefixes | `dual_fast_step.py:258`, `:279`, `:305` | The local rate is Pa minus current-state G(q)dotq; torque derivative remains qdot. Discrete hard prefix sensitivities include signed potential changes and upper spill through replay. H shaping is unchanged. |
| Snapshot and point identities | `dual_fast_step.py:29`, `:132`, `:323` | New-mode snapshots/actual candidate dispatch bind mode and reference; actual human body/local mapping is checked even when inactive. Archival default snapshot hashes remain unchanged. |
| Common Brake/Yield | `common_brake.py:178`, `:207`, `:305` | All propagated snapshots retain mode/reference. Both reserves come from the same actual settled path, including held commands and finite terminal segment. No extra gravity tail settlement. |
| Certificates and paid rebase | `recovery_certificate.py:29`, `:74`, `_settle_cached_accounts`, `rebase_certificate` | New mode binds both prefix/terminal accounting and mapped point. Cached native traces must contain delta_U_g_J; each is resettled once at candidate balances with cap chronology. Paid rebase changes balances conservatively without changing physical commands. |
| Runtime private/commit | `demo_runtime.py:160`, `:361`, `:388`, `:420` | Guards bind the full config, model, point/input, queue and cumulative ledger state. Private actual execution checks potential endpoint and signed delta against the certified prefix before committing all ledger fields. |
| Recover admission | `demo_recovery.py:63`, `:197`, `:270` | Full independent route remains required. Soft-rate admission subtracts P_g_instantaneous, with the new residual cap branch; all money/continuation checks use new actual banks. |
| Main scheduling/cache | `continuous_demo.py:106`, `:223`; `stage9_study.py:101` | Clones preserve accounting; exact signatures/config/input bind cache reuse. New known input is installed and its command suffix certified before activation. Raw E/H guards use actual settled banks; paid transfer rebases joint continuation. |
| New runner | `stage11_study.py:24`, `:46`, `:78` | Explicit 3 J/8 mJ mission admission precedes mission stepping; main mode is gravity_settled. A healthy finite observation can finish without an E trigger; no fake termination is introduced. |
| Audit and visualization | `stage11_evidence.py:audit`, `:audit_protocol`; `stage11_visuals.py:26`, `:150` | Audit independently reconstructs Ug endpoints, actuator/human work, payment chronology and caps from the archived model/actual q. Visuals use actual new-mode banks and thresholds, requiring native residual channels rather than applying a display correction. |

## Legacy scope boundary closed

`recovery_study.run_recovery_case` is a standalone Stage4A whole-actuator-work
fixture: its private low-funding setup and sampled nominal-rate diagnostic are
legacy-only. The supported Stage11 path calls its mode-generic `funding_budget`
helper, not that fixture. A guard at `recovery_study.py:296` now rejects any
non-`actuator_work` mode **before mkdir or dynamics**, directing callers to the
Stage11 supported runner. The existing actuator-work branch is unchanged.
`stage5_wrench.DirectFastReplay` similarly refuses the unsupported new mode
rather than silently settling it as whole actuator work.

## Focused checks

Command:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m pytest -q tests/test_stage11_gravity_routes.py
```

Result: **13 passed in 8.26 s**. Output:
`results/stage11_gravity_routes_20261119/post_review_routes.log`.

The two additional checks are (1) central directional finite difference of
native conservative potential against `gravity_power` at the actual seed,
including the opposite velocity sign (relative tolerance 1e-7, absolute 1e-8 W),
and (2) a minimal mock proving the legacy fixture refuses new accounting before
creating an output directory or accessing dynamics. The derivative check alone
also passed in 6.08 s (`directional_derivative_test.log`). Prior route checks
cover actual/replay equality, unchanged physical arrays versus default mode,
both signs of deltaUg, same-step cap, hard prefixes and soft offset, queued
paired tail/rebase, accounting/material-point mismatch, and unsupported gravity
settings.

## Limits

This source and finite-native-step evidence does not establish intersample,
unknown-gravity, uniform uncertainty, recursive-feasibility or realtime claims.
Zero certified contact/robot dissipation credits remain explicit. The gravity
exchange is conservative model accounting, not a measured motor-regeneration
claim. Final protocol audit must separately report actual input ends, paid full
refills, post-Recover operating time and any genuine guard/latch; onset count
alone is not a substitute for those trajectory measurements.
