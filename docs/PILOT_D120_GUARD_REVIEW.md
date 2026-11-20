# Bounded independent D120 pilot guard review — 2026-11-20

**Confirmed: the pilot's first actual departure from Track is human Brake at 32.300000000063214 s, with healthy prior Track contact. The saved pilot stops during Brake; completed Brake, Yield, restoration and Recover are not established by this trace. This is not a final mission or movie-SHA review.**

C cwd `/Users/carl/code/contactPassivity/results/worktrees/track-compliance` and branch `track/compliance` asserted. Pilot root: `results/track-compliance/outputs/force_field_v1/advisor_three_pushes/exploration/w1_gain0p1_strong/D120_cancel1_r04_hold6`. Existing native records, central field/hand algebra and FK/Jacobians only; no dynamics, replay, controller computation, agents or code changes. Only this document was written.

The pilot resumes the quiet context at 29.180 s. Its actual strong input starts at 29.181 s: K0, D120 rank-one matrix along `[-0.6893305476943905,0,-0.7244469587315222]`, zero anchor offset/velocity, 0.4/6/0.4 s ramp/hold/release. Field is weight 1, gain 0.1, with the original deadband and target cap. Missing per-case config/initial files were explicitly read from the saved `../prefix` records in memory, not silently supplied to a final audit.

## First cause and actual banks

| Actual fast source | Mode / scheduled phase | H, mJ | Raw theta H, mJ | Fn, N |
|---|---|---:|---:|---:|
| 32.299 | Track / Track | 1.213962517 | 1.213617179 | 9.899456772 |
| 32.300 | Brake / Delay | 1.213460970 | 1.213617179 | 9.900751397 |
| 32.301 | Brake / Brake | 1.212961141 | 1.213617179 | 8.913655952 |

The last Track H gap is **+0.345338 µJ**; the guard source gap is **−0.156209 µJ**. `raw_theta_H = R_H + eta_H = 0.063617179 + 1.15 mJ`. Logged actual balances equal native `B_H_start` and available E exactly. Delivered packet order 917 is 10 ms old at the guard; packet timing, paired reserves and raw-threshold arithmetic reconcile. The independent guard event is `continuous-038639`, `human_guard_brake`, at the same timestamp. E's guard gap is **+2.869368981 J**; no terminal latch is set.

All 36,480 native intervals before departure are Track, with Fn **9.756732336–10.005100975 N**. Strong-onset H is 8 mJ. Actual outgoing human work to guard is **6.786539030 mJ**, equal to H depletion; there is no incoming human work, H spill or paid E-to-H transfer. Power sign/identity, declared hand-force reconstruction, native execution marks and original torque/kinematic/account checks pass on the saved observations. Whole-record E/H closure errors are at most **4.62e-14 / 4.65e-17 J**, including real credit deposits already present in raw cT.

The only recorded pre-guard attempt is `shorten_nonzero_long_queue` at actual source 29.181 s: a proposed long queue predicts nonzero correction at 29.304 s and is replanned at the unchanged actual source. No `proposal_rejected_stored_fallback` or earlier actual Brake occurs. Shorter rejected Brake-duration trials inside backup search are proposals, not executed mode changes. The last selected certificate records duration 0.24 s; this is planned coverage, not evidence that its full suffix executed.

## Last Track QP and native/model distinction

At 32.299 s: shaped theta H **1.181180 mJ**, pH **0.502216050 mW**, represented delta peak **0.193277469 Nm**, effective field weight **0.032664147**. All **2,996 solved strong Track QPs have L1 optimum zero**; the last sigmaH is 1e-8.

The saved nominal `dpH+8pH` is **0.030552800108 W/s**, versus `16*(H−thetaQP)` **0.000524520277 W/s**. The represented correction gives **0.000524530277 W/s**, budget+sigmaH. Yet `psi=4*(H−thetaQP)−pH` is already **−0.371085981 mW**. Executed affine dpH is −0.003493198124 W/s; measured forward-1ms dpH is −0.001760154921 W/s, a **+0.001733043202 W/s model gap**. The frozen-contact approximation is explicit in [dual_fast_step.py:328](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/dual_fast_step.py#L328). Thus zero L1 slack does not imply a native asymptotic barrier: actual H crosses the delivered raw threshold in this pilot without prior contact loss or a changed guard. This finite observation is not a general invariant proof.

## Actual dispatch and V5 stop

The raw log contains **one Delay tick and 99 physical Brake ticks** after supervisory Brake. Delay's applied torque equals the last Track torque exactly. Physical Brake starts at 32.301 s. All 100 post-guard ticks have `qp_allowed=false`, `qp_status=not_run`, certified policy dispatch; no fresh field/QP solve occurs. Representative actually applied torques, rounded for display, are:

| Source | Actual tau, Nm |
|---|---|
| Guard / Delay 32.300 | `[0.277750,-47.034889,-2.980511,17.080734,-0.398575,-0.440016,0.000011]` |
| First physical Brake 32.301 | `[-0.022250,-47.334889,-3.230511,17.330734,-0.570795,-0.290016,0.000004]` |
| Last saved Brake 32.399 | `[0.001033,-52.371760,-3.773583,19.126313,-0.566518,0.024731,-0.000000221]` |

Native applied torque equals ctrl, each fast command is held over four native intervals, and amplitudes/slew pass original bounds. Peak per-joint Brake slew is `[300,300,250,250,172.220152,150,0.007152] Nm/s`. Full exported certificate command arrays are unavailable for an independent whole-plan command hash; actual commands, dispatch marks and native identities are the evidence here.

Through the saved endpoint 32.400 s, observed maximum H debit is **61.510901048 µJ**, below delivered **63.617179496 µJ**. Maximum E debit is **0.447166625 mJ**, below delivered **0.449786333 mJ**. H ends at **1.151950069 mJ**. The H/E interval closures are 1.75e-18 / 1.55e-15 J, with no payment or spill. These are measured partial-suffix bounds, not completed-backup totals.

Fn first falls below 1 N at **32.3215 s**, after physical Brake begins. Its observed post-guard minimum is **0.021922211 N**, not exactly zero. The archived [V5 observer:72](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/exploration/w1_gain0p1_strong/screen_c_advisor_v5.py#L72) applies its 40-native-row low-force stop without a mode condition. All final 40 rows meet it; `engine_result.first_failure` preserves the diagnostic observer exception at 32.400 s, still in Brake. The selected [V2 observer:113](../scripts/run_c_advisor_v2.py#L113) explicitly restricts this low-force condition to Track. The stop therefore does not precede or replace the pilot's human first cause, but it prevents completion evidence. No actual Yield/Recover is logged. Last joint speed is 0.015460511 rad/s, while last-source pH is 4.7727393e-5 W, still above the strict Yield tolerance 1e-7 W; stopped-Yield admission cannot be claimed.

## Freeze and evidence bindings

I verified all **158 runtime hashes**, SOURCE manifest hash, selected V2 runner/host hashes and both recipe hashes in [SELECTED_D120_SOURCE_FREEZE.json](../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/SELECTED_D120_SOURCE_FREEZE.json). Method commit is `fa4c21eac91ab7ab6a338a66428bf73ef66332d8`. Both selected recipes declare weak/medium/strong with identical future D120 input and weight 1/gain 0.1; excluding label, field enable and declared maximum_s (ON 23 / OFF 4.5), their remaining contents are identical. V3/pulse is not selected. This static freeze check is not a review of either running final trace.

| Immutable artifact | SHA-256 |
|---|---|
| Pilot run/physical_log.npz | `565c97e00724c096c474455af6477edeb1a9ee174ef4fb98de087f256f472d47` |
| Pilot run/ticks.json | `d9e6db0948bebf5f742b40a6590e8912dc483c6936e338b0b28dd04b14f66fc2` |
| Pilot run/inputs.json | `4f5c8c1459a163123cb1b242808d540b09c2e31e438c89a0a520b548500d4bd9` |
| Pilot run/attempts.json | `48218eed241b21800225895aa56f3a185ca5d8a7107b01de7eef7353a9d6884c` |
| Pilot engine_result.json | `603280410a25e384ff5062fe2f61372138916dc4032f86a479dd1e65ee4a022d` |
| SELECTED_D120_SOURCE_FREEZE.json | `48a25b00e09a7fac0318b71f9ac63732db3e64ed133ffa33980b3022d49de006` |

Pilot first-cause evidence is supported; the pilot remains explicitly stopped/incomplete. Fresh uninterrupted ON, matched OFF, completed physical backup/restoration/recovery and the exact export remain for the reserved final reviews. **Neither final movie-SHA review cycle is completed.**
