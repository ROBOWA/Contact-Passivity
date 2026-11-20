# Independent architecture review: human guard as first Brake cause

**Verdict:** the architecture permits a human raw-reserve guard before physical rejection. That outcome is demonstrated by the permitted A diagnostic, but is **not demonstrated with C's active field**. The old C ON history spends almost no H during its active-field pushes and enters Brake through rejected proposals. Increasing force alone is a poor screening direction: following the force replenishes H and can disturb table contact first.

Review scope: asserted cwd `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`, branch `track/compliance`; initial HEAD `1e34414`. Read pinned Git objects and permitted evidence only; no simulations, source edits, installs, commits, publication, or other-session inspection. This file is the sole review write. New C result destination is `results/track-compliance/outputs/force_field_v1/advisor_three_pushes`; no results there were available during this review. This is a planning assessment, not final execution approval.

Evidence notation:

- `A@e435` means Git commit `e435384d740395e9ca256a33872ae20e25ca9b33`; source paths below start at its repository root. `A@09ce` means `09ce00a528a7f326b489e076f538d1dd352319ed`.
- `C0` means the unchanged local reference `results/track-compliance/outputs/force_field_v1/three_pushes_A09ce00a/execution_v2/kuka_table_sim/`.
- `Crun` means local `results/track-compliance/outputs/force_field_v1/three_pushes_A09ce00a/runs/ON_v2/run/`.
- `Ad` means the explicitly permitted read-only `/Users/carl/code/contactPassivity/results/worktrees/track-failure/results/track-failure/outputs/stage13_advisor_continuous_20261120/diagnostic_01b/`.

## What can actually be exhausted

Outgoing human power is `p_H = -f_H · v_H`, measured at the same link4 material point, with force **human on robot**. Thus resistance to motion spends H; motion along the force refills H. Native settlement is

```
B_H(next) = B_H - dt*p_H - spill_H
B_H(t) = B_H(0) - integral(p_H) - cumulative_spill_H + paid_E_to_H
g_H(raw) = B_H - theta_H(sw)
theta_H(sw) = R_H(latest delivered paired packet) + eta_H
R_H(cursor) = max(0, max_future[B_H(cursor) - B_H(future)])
```

Sources: `A@e435:kuka_table_sim/dual_fast_step.py:224–260`, `dual_ledger.py:85–114,116–133`, `recovery_certificate.py:218–225`, `common_brake.py:76–81`, `dual_supervisor.py:228–253`.

The quantity intended to reach zero is **raw headroom `g_H`**, not necessarily the account `B_H`, cumulative positive outgoing work, or QP slack. If “netH” means remaining usable reserve, use `g_H`; if it means net expenditure, use the signed settlement above. A rising delivered reserve can exhaust raw headroom even with constant H; identify that as a reserve-driven guard, not measured account depletion. Upper spill discards incoming work at the cap, so lifetime signed work alone also does not reconstruct H without spill and transfers.

Actual recipe: `B_H(0)=H_cap=8 mJ`, `eta_H=1.15 mJ`, `eta_E=15 mJ`, `lambda_H=(4,4)`, `lambda_E=200`, shaping rates `gamma_H=0.01 mJ/s`, `gamma_E=5 J/s`. These are the recorded values in `Crun/config.json#/config` and `Ad/run/config.json#/config`, rather than the different generic `SupervisorConfig` defaults. At negligible reserve, approximately **6.85 mJ** must be spent from a full H account. At a larger reserve the guard can occur sooner.

Raw checks run **before** shaping/new QP, after due reserve delivery: controller `b_E <= theta_E(sw)` wins over simultaneous human `B_H <= theta_H(sw)`. Human guard in Track/Recover selects ordinary Brake→Yield; controller guard latches terminal shutdown. Packet samples occur every 10 ms with alternating 2/3 ms delivery delay and 50 ms maximum age. Sources: `A@e435:dual_supervisor.py:382–465`, `stage9_study.py:272–279`, `dual_supervisor.py:30–39,228–248`. These paths are under `kuka_table_sim/`.

**Zero is not categorically inaccessible.** Hard rows enforce the physical zero floors, not `B_H >= theta_H(sw)`; native zero is allowed within existing tolerances. Correct operation should dispatch at a positive H reserve threshold, so requiring actual account zero is the wrong success criterion. No lower clipping is present. A general finite-time inaccessibility claim for the soft QP margin is also unjustified: raw and shaped thresholds differ, packets change, rows are local approximations, and slack/discrete execution exist.

The narrower mathematical statement is valid: away from spill/transfer switches, with a fixed common threshold, exact continuous zero-slack HOCBF enforcement, `h=B_H-theta>0`, and initial `-p_H+4h>=0`, the inequality below implies `h(t)>=h(0)*exp(-4t)>0` at finite time. Those assumptions are not the implemented raw guard contract.

## QP protection and C's competing objective

The human local row is

```
dp_H/dt + 8*p_H <= 16*(B_H-theta_H(qp)) + sigma_H
P_a-P_g           <= 200*(b_E-theta_E(qp)) + sigma_E
```

The first row uses a frozen current-contact acceleration model, including spring/damper/window derivatives. Credits are zero in these local rows. Sources: `A@e435:kuka_table_sim/continuous_demo.py:101–104`, `dual_fast_step.py:321–365`, `spring_hand.py:199–224`.

Level 1 minimizes `sigma_H + sigma_E` with the actual recipe's unit normalizers/weights; it does not impose human-first lexicographic ordering between those two rows. Level 2 minimizes tracking plus C's field cost with total slack bounded by `Level1_optimum + 1e-8`. Physical/actuator/slew rows have no slack. A Level-1 `hard_affine_infeasible` therefore cannot be attributed to HOCBF softness exhausting a hard H reserve constraint. Sources: `A@e435:demo_qp.py:71–83`, `dual_candidate_qp.py:90–96,190–220,249–273`.

C0 adds only the Level-2 cost

```
a = smootherstep(clamp((norm(f_H)-0.1)/0.9, 0, 1))
w_eff = 1000*a
v_target = a*0.04*tanh(0.01*norm(f_H)/0.04)*unit(f_H)
J2 = 0.5*delta_tau' H0 delta_tau
     + 0.5*w_eff*norm(vH0_plus + GH*delta_tau - v_target)^2
```

Sources: `C0/force_field.py:12–19,63–81,99–114`; its linear term is propagated through `C0/demo_qp.py:65–96`, `dual_candidate_qp.py:204–241`, and represented-command postchecks in `stage9_candidate.py:57–88,138`. Active-field nominal shortcuts are disabled. HOCBF/lex budgets remain upstream of this cost, and affine 15 N force rows remain hard even under native-upper advisory. Other hard rows cover zero accounts, joints/speeds, workspace and TCP speed; nonlinear verification also checks unexpected contacts. See `A@e435:dual_fast_step.py:273–319`.

If actual velocity follows the field exactly, `p_H=-gamma*norm(f_H)^2 <= 0`: **that regime cannot drain H through outgoing work**. At 1 N the target is 9.797 mm/s and corresponding outgoing power is −9.797 mW; at 6.8 N they are 37.416 mm/s and −254.431 mW. These are formula evaluations, not executed predictions. With error `e=v_H-v_target`, spending requires `-unit(f_H)·e > norm(v_target)`.

Contact does **not** freeze signed H refilling. It freezes paid transfers: `A@e435:stage9_rounds.py:101–121` and `paid_recovery.py:177–191`. Table-dissipation credit goes to E, not directly to H (`dual_ledger.py:99–108`). Quiet paid refills and full-H onset gates also prevent accumulating depletion across separate admitted pushes (`stage9_rounds.py:23–66`).

## Prefix truncation, actual dispatch, finite backup

The planning repair already exists in both pinned A versions and C0. `A@e435:kuka_table_sim/continuous_demo.py:175–218` tests provisional settled accounts against the known raw schedule **before constructing a candidate at that node**. `stage9_study.py:424–447` truncates a nonempty prefix, certifies its tail, and preflights it; an empty prefix reports `source_raw_guard_not_dispatched`. The next actual root must dispatch the raw guard. A truncation record alone is not an actual Brake.

Preflight may label already prepared commands `pending` after an interior guard; it does not authorize fresh Brake QPs (`demo_supervision.py:108–194`). Native execution must match the certified q/v, torque, force/point/velocity, balances and powers exactly (`demo_runtime.py:399–413`). The public state and supervisor forecast are adopted after successful batch commit (`demo_runtime.py:469–494`; `stage9_study.py:494–506`). A rejected proposal instead invokes `candidate_fault` and stored fallback (`stage9_study.py:467–477`, `dual_supervisor.py:467–478`): that is a different first cause.

The backup reserve is **maximum prefix debit**, including Delay, Brake and finite strict Yield, not terminal signed work or gross positive work. Later incoming human work cannot pay an earlier debit retrospectively. Every accepted task prefix still needs its complete same-input finite backup (`continuous_demo.py:229–280`; `common_brake.py:146–205`). A reserve packet describes the remaining certified route, which can include queued task commands; it is not automatically an immediate-Brake certificate (`recovery_certificate.py:1–8,218–225`).

The actual A diagnostic gives a complete positive-floor example:

|Fast boundary (s)|Mode / scheduled phase|H (mJ)|raw threshold (mJ)|shaped threshold (mJ)|R_H (mJ)|
|---|---|---:|---:|---:|---:|
|62.052|Track / Track|1.194500341|1.191677222|1.158710000|0.041677222|
|62.053|Brake / Delay|1.189872727|1.191677222|1.158710000|0.041677222|
|62.054|Brake / Brake|1.185265481|1.191677222|1.158710000|0.041677222|

Evidence: `Ad/guard_neighbors.csv:2–4`; `Ad/run/ticks.json` zero-based indices 1173–1175; human event `continuous-005027` and dispatch `continuous-005029` in `Ad/run/events.json`. At the guard E is 1.721143908 J against 0.015098025 J; reserve order 118 is 4 ms old. Raw headroom is −1.804495 µJ while shaped headroom remains **+31.162727 µJ**. The previous QP has `sigma_H=1e-8` and active human row. Raw guard accessibility does not require shaped headroom zero.

`Ad/run/attempts.json[1]` truncates the 62.049 s proposal from 10 to 4 steps at the future 62.053 s node. The matching committed native rows and human dispatch establish actual causality. `Ad/run/brake_search.json` at 62.049 s selects the existing 1.2 s damping Brake after shorter candidates fail stopped handoff; those failed candidates are forecasts, not executed motion.

Independent readback of `Ad/run/physical_log.npz` gives **6.810127273 mJ outgoing work before the guard**. After dispatch, maximum further account debit is **0.040805284 mJ**, H minimum **1.149067442 mJ**, then incoming work **48.291009740 mJ** fills H to 8 mJ, with **41.440077182 mJ** spill. The observed extra debit fits the delivered **0.041677222 mJ** reserve despite later negative terminal net debit. Physical Brake begins one millisecond after supervisory Brake; Yield begins 63.254 s. This is a one-input A diagnostic from a different admission, using pre-repair recovery source, with no paid Yield transfer. It is not a successful three-push C demonstration or proof of paid recovery.

## What old C actually establishes

Direct readback of `Crun/physical_log.npz`, using each recorded `inputs.json` window:

|Push|peak force (N)|H minimum (mJ)|signed outgoing work (mJ)|positive outgoing work (mJ)|
|---|---:|---:|---:|---:|
|weak|0.042313|7.832636850|+0.167363150|0.167363150|
|medium|2.430699|7.993352213|−24.400569573|0.006647787|
|strong|1.875950|8.000000000|−14.349096144|0|

Full push windows include supervisory responses, so these are not isolated Track field effects. First actual Brake is 57.280 s, with **H=8 mJ, raw H=1.15 mJ, R_H=0**, from `hard_affine_infeasible`; the next fallback begins 62.380 s, again H=8 mJ. The latter rejects a hypothetical 62.388 s reference node. Sources: `Crun/attempts.json`, `ticks.json`, `summary.json`. No human guard is established. The exact first hard-row conflict was not isolated and must not be guessed. Global raw H thresholds span **1.15–1.317359602 mJ**; these remain far below the observed H minimum.

Pinned comparison: guard, ledger, HOCBF, prefix truncation, QP core and Stage9 runner are unchanged between A@09ce and A@e435 for the inspected modules. The substantive recovery change is `A@e435:kuka_table_sim/recover_reference.py:199–214,335–415`, preserving the contact governor after the recovery reference/ramp/blend. C0 instead has the older contact-loss exception at `recover_reference.py:314`, plus field propagation at 197–198. The repaired execution must compose both behaviors. This review does not validate that new composition; it leaves C0 untouched.

## Practical screening recommendations

1. **Screen signed resistance and raw headroom first.** Record `f_H·v_H`, signed/positive work, spill, paid jumps, `B_H`, `R_H`, raw/shaped thresholds and `b_E-theta_E`. Reject a profile as an H-depletion candidate if it persistently follows the force, stops before spending enough, or cannot certify its finite backup. Track first rejection and its actual root separately from hypothetical failing-node time.
2. **Favor sustained modest planar resistance over simply larger force.** A predeclared spring/anchor trajectory opposing the measured onset motion, or planar damping, is a plausible input-only regime. Choose phase/direction for small table-normal coupling and keep actual wiping/contact moving; SEARCH/HOLD slows the progress clock (`A@e435:kuka_table_sim/contact_governor.py:31–45,66–75`) and can remove the source of expenditure. A stationary anchor can reverse the power sign as the point moves; onset opposition is insufficient.
3. **Include the partially active field range.** At 0.2 N, field weight is 11.533 and target 0.0230 mm/s; at 0.3 N, 76.411 and 0.2288 mm/s. These formula values suggest more room for task-driven opposing motion than the fully active 1+ N regime. At a hypothetical sustained 10 mm/s opposite motion, 0.2–0.3 N gives 2–3 mW, requiring roughly **3.4–2.3 s** to spend 6.81 mJ. Those are work estimates, not predicted trajectories; ramping, slowing, direction rotation, HOCBF response and refill can invalidate them. Below 0.1 N the field is inactive, so success there would not demonstrate active-field compliance.
4. **Keep profile duration/release compatible with the existing backup horizon.** More resistance or longer hold can fail stopped Brake/strict Yield before the guard, even at low instantaneous force. Inspect selected Brake duration, maximum prefix debit and stopped/strict-power entry; terminal net debit alone is inadequate. Preserve existing budgets, floors, priorities and physical rows.
5. **Require first-cause evidence before selection.** The first actual Track departure must have `human_guard_brake` and verified dispatch reason `human`, `B_H<=R_H+eta_H`, positive E headroom and nonnegative native accounts, with no earlier candidate/physical/expiry Brake. Verify actual active field samples/cost and represented torque, distinguish Delay/pending from physical Brake, and then separately verify stopped Yield, legitimate measured/paid restoration, measured Track handoff and continued contact wiping. A raw truncation, SEARCH state, rejected future tail, or recovery prediction cannot satisfy these checks.

Accordingly, there is no architectural veto on raw human-guard-first C operation. There is a genuine impossibility for **depletion by outgoing work while always moving along the field**, and a conditional finite-time barrier result under the stronger ideal assumptions above. The useful tunable regime is sustained actual opposing work with feasible physical and backup margins; an executed C pilot is still required to establish that regime.

## Follow-up: repaired source, passive input feasibility and context cloning

Read-only follow-up in the same asserted C cwd/branch. `C1` below is `results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/`; `P` is its sibling output directory `../exploration/` (that is, `results/track-compliance/outputs/force_field_v1/advisor_three_pushes/exploration/`). All 158 entries in `advisor_three_pushes/SOURCE.json#/source_sha256` matched the frozen files when checked. The repaired recovery module is pinned A@e435 plus the two-line field-configuration propagation, as recorded in `source_versions/C_on_e435_recover.patch`. No native code, harness, recipe or result was changed in this review. The estimates below evaluate formulas and saved matrices only; they are not new rollouts or successful profile predictions.

### Passive damping spends H, but a short backup can make the raw guard unreachable

For a stationary anchor, zero K, planar or rank-one orthogonal projector `P`, nonnegative window `a(t)` and damping D:

```
u = P*v_H
f_H = -a*D*u
p_H = a*D*norm(u)^2 >= 0
dp_H/dt = a_dot*D*norm(u)^2 + 2*a*D*u·u_dot
```

Thus damping never refills H through port work, including after velocity reverses. But its expenditure vanishes as motion stops. The field target opposes the current damped velocity and also promotes stopping; the earlier force-following refill example does not apply to a pure stationary damper. Source: `C1/spring_hand.py:120–143,199–224`, `force_field.py:63–81`; recipe semantics `scripts/run_c_advisor.py:65–79`. For K=0 the anchor offset is irrelevant; a moving anchor would change this passivity argument.

A useful **conditional nonexistence bound** follows from the actual HOCBF coefficients. Take a fixed shaped threshold `theta_q=eta_H`, exact continuous zero-slack enforcement and initial inner condition `psi=4h-p>=0`, where `h=B_H-theta_q`. Then

```
p_dot + 8*p <= 16*h
psi_dot + 4*psi >= 0
0 <= p <= 4*h,     h(t) >= h(s)*exp(-4*(t-s)).
```

If every delivered reserve additionally obeys `R_H(s) <= kappa*p(s)`, with packet age at most A, then

```
B_H(t)-eta_H-R_H(s) >= [1-4*kappa*exp(4*A)]*h(t).
```

Consequently **`4*kappa*exp(4*A)<1` rules out a raw human guard in that reduced regime**, regardless of how long a damper is held. Enough constant-speed work on paper does not defeat this bound.

The existing backup requests `bias-20*M*v` (`C1/compliant_yield.py:19–30`, `common_brake.py:267–301`). With frozen geometry, no slew saturation or other forcing, and plateau damping, this suggests velocity decay at least 20/s and damping-work reserve approximately `p/(40/s)`. Adding 10 ms of constant-power queued commands and the existing 1 ms Delay gives illustrative `kappa≈0.036 s`. At A=13 ms, `4*kappa*exp(4*A)=0.151686`, comfortably below one. **This is not a proved bound for the native contact robot:** contact forces, changing Jacobians, actuator/slew saturation, ramp-up, future scripted input and a longer queued prefix can invalidate `R<=kappa*p`. Actual R is the full certified remaining-route maximum debit, not an immediate stopping-work estimate.

Ordering remains raw guards → shaping → Level 1 slack minimum → Level 2 field/tracking → native verification plus full backup → commit. Exact sources: `C1/dual_supervisor.py:382–465`, `dual_candidate_qp.py:204–216,265–277`, `stage9_study.py:272–279,424–506`, `dual_fast_step.py:295–367`. Unlimited soft slack cannot itself make Level 1 hard-infeasible. The actual row is a frozen-contact model, not a native invariance theorem; the A diagnostic above already shows raw guard crossing while shaped headroom is positive.

For moving shaped thresholds, the corresponding inner inequality is

```
psi_dot + 4*psi >= -sigma_H - epsilon_native - 4*theta_q_dot,
```

where epsilon_native is the actual derivative/model gap. Shaping increases by at most **0.01 microjoule per 1 ms** (`C1/continuous_demo.py:47–52`, `dual_candidate_qp.py:30–44`). This, positive Level-1 slack, native-model error, reserve jumps or longer pending work can defeat the ideal bound. They are possible mechanisms, not evidence that a particular C pulse reaches the guard. In particular, do not hold an earlier 40 µJ reserve constant while reducing damper power: a fresh short-backup reserve normally shrinks with that power.

A faithful analytic slowdown example: assume a 15 mm/s plateau with D=20 Ns/m, no prior field slowing and theta_q fixed at 1.15 mJ. Initial power is 4.5 mW. The row binds at `h=p/2=2.25 mJ`, after about 1.022 s of constant-speed debit from h=6.85 mJ. Saturating the zero-slack row thereafter gives

```
h(s) = 2.25 mJ*(1+2*s)*exp(-4*s)
p(s) = 2.25 mJ*(2+8*s)*exp(-4*s),  s in seconds after binding.
```

After another 1.0/1.5/2.0 s, h is **123.631/22.309/3.774 µJ**, while p is **412.102/78.081/13.586 µW**. H approaches a positive floor; the backup reserve shrinks too. This corrects any interpretation of the earlier work-only 2–3 s estimate as a guard-feasibility prediction.

Strict finite Yield is a separate constraint, but pure damping is not automatically impossible there: the implemented tolerance is `p_H<=1e-7 W`. D=20 therefore requires damped speed at most **0.07071 mm/s** at full activation. Ideal 20/s decay from 15 mm/s takes about **0.268 s**, suggesting the existing 0.32/0.64 s Brake candidates could suffice absent saturation/contact transients. It does not prove their acceptance. See `C1/common_brake.py:282–302`.

Low K changes the sign possibilities. For fixed anchor and plateau, `p_H=d[0.5*K*norm(P*(x-anchor))^2]/dt + D*norm(P*v)^2`: spring relaxation can refill H. K=5 N/m, initial opposing offset 20 mm would need **36.04 mm additional opposing travel** to store 6.85 mJ without damping. Windowing also changes stored spring energy, so a windowed/preloaded spring is not the same unconditional passive-port example as K=0 damping. No short successful C guard profile follows from these formulas alone.

### What the cloned context preserves, and what R2 proves

`scripts/advisor_c_host.py:19,42–57,60–83` captures the loop's live simulation, controller, supervisor/queued packets/shaping clocks, complete ledger and escrow, contact/payment history, route/cursor/cache, task-credit clock, scheduled inputs and logs. Mutable state is deep-copied; native `mj_copyData` preserves derived actuator/contact state beyond the integration snapshot. The model, immutable hand programs and certificate proof roots retain the aliases required by execution guards. Source snapshot and controller hashes are checked. I found no omitted core live-in for the present pre-input loop; a source-only AST comparison confirms the saved R2 loop body equals the frozen original after removing the inserted leading yield.

This is sufficient in design for **in-process, sequential, paused pre-input exploratory branches**, with these qualifications:

- The yielded dictionary is not a durable checkpoint: its objects remain live references. Clone while its generator is paused; resuming the source and later using an old dictionary can combine advanced objects with old scalar cursors. There is no process-restart serialization here.
- Shared models/cache proof roots and certificate replay scratch objects must remain unchanged and be used sequentially. Historical event/cache-entry dictionaries are shared under an append-only convention. The copy is not an unrestricted independent graph for concurrent mutation.
- Manual `STATE_NAMES` and the AST splice are tied to this engine version. Resume arguments/configuration and the episode factory remain caller responsibilities; maximum_s is measured from preserved t0. A new future input is legitimate only before installation, with new certification. Editing an installed hand or cached queue is not covered.
- The current boundary assertion omits `boundary_state_id`. It works for current routes, whose field integration does not supply those IDs; a route that requires auxiliary IDs would fail this assertion (`C1/recovery_certificate.py:159–180`). Later Yield entries retain older certificates in `yield_entries` (`continuous_demo.py:329–337`); such roots and recovery-prepared certificates are not all explicitly memoized, so copying a post-Yield/recovery context is not established and may fail on certificate `MappingProxyType` storage. Deep-copying the full physical/QP history also grows expensive.
- `scripts/screen_c_advisor.py:23,53–60` currently requires `episode_index==0` and substitutes a single future push. Its cases are isolated profile diagnostics, not the actual third push after the selected weak/medium history. Final continuous execution still needs its own check.

**R2's route-hash exception is substantively reasonable and does not loosen controller identity checks.** Runtime stamps `sha256(repr(p.cert.identity))` at `C1/demo_runtime.py:481–485`; `RouteIdentity` includes process-local `hand_object_id` (`recovery_certificate.py:65–70`). Fresh equal hand programs can therefore have different identity-derived metadata. The strict actual hand identity check remains at `demo_runtime.py:191–202`, and certificate/model/payload bindings remain at `recovery_certificate.py:159–214`.

Actual recorded R2 evidence is `P/damping_default_r2/CLONE_PARITY.json` and `CLONE_IDENTITY_METADATA.json`: source **28.180 s**, successor **28.181 s**, 90 native fields examined; only `task_verified_route_sha256` differs, and the serialized identities differ only in hand_object_id. Snapshot/controller equality and each branch's boundary check are asserted by `scripts/screen_c_advisor.py:31–45`.

**Narrow the advertised scope:** this is two resumed clones agreeing on one next batch. It does not compare a clone against the original generator's un-cloned successor, directly compare supervisor internals, or establish later credit/payment/recovery equivalence. The code allows the entire route-hash column to differ and compares only the successor certificates' identities; it does not reconstruct every changed row's expected hash from that row's dispatch certificate. Those are proof-coverage gaps, not evidence of a physical discrepancy. Keep both raw identities/hashes, retain strict per-branch checks, and do not call the result byte-identical provenance or general full-history parity. Reviewed host SHA256: `f2d5053108809bf2f0b8c1f69465f18c0b449723746abb0e3ea47580ccde71a4`; R2 screen SHA256: `c10e30aa48795d6a40ff4bb4e8489d30735c5d7c81a66b7fcb3d4f0bf7ba0461`.

### Pilot02: quantitative normal coupling and an inexpensive axis bracket

Frozen readback window: `P/medium_default_02/run/physical_log.npz`, medium **25.981–26.490 s**, 2,036 native rows. SHA256 `cddfc2f1ec60be74149826ff24b07237ea8eeec7e8cd5de42a2fb449c49fb6f3`; paired ticks SHA256 `e31c3d166e96050c4624218d533bed5b8fb02def128db398c638279829f3090f`. These are partial actual logs, not the final ongoing result.

Observed **Fn=8.782328–15.355061 N**, force peak **0.842166 N**, H minimum **8 mJ**, signed outgoing work **−2.197180 mJ**; available E changes **2.985596→2.973629 J** in this medium window. Thus the previously reported 8.78–13.06 N envelope does not cover the later prefix: it already exceeds the advisor's 15 N quality criterion, without demonstrating H spending or a Brake.

|Time after onset|human force N|native Fn N|metered tool normal velocity mm/s|field weight|
|---|---:|---:|---:|---:|
|0.100 s|0.442800|9.449940|+0.227913|284.972|
|0.200 s|0.839649|12.054613|−0.391179|957.480|
|0.300 s|0.806993|12.966403|−0.171842|930.379|
|0.400 s|0.776679|14.427639|−0.274951|898.442|

The metered tool normal velocity spans **−0.711097 to +0.346181 mm/s**; the force-weighted contact centroid moves down **47.404 µm**. That centroid is not the TCP position (`C1/oracle_physics.py:97–129`). These are coupled observations, not an identified Fn/force gain or a causal ablation.

At **26.423 s**, the saved QP first labels `force_endpoint_upper_N:3` active, while actual native/endpoint Fn is **15.347441/15.349266 N**. The saved local field map gives nominal endpoint material-point z velocity **−0.179426 mm/s**, and `GH*(represented torque−nominal)` adds **−0.106080 mm/s**, despite the z target being zero; torque correction peak is **0.303704 Nm**. The affine endpoint row is binding while the advisory native value exceeds 15 N. All source hard rows remain present: `C1/dual_fast_step.py:318–324,384–403` constructs 5 mNm central differences of force/endpoint-force rows. Predictor and true contact differ and native upper is advisory. The logs save active row names, not the full force-row Jacobian, so an exact `dFn/dtau` or isolated field contribution to Fn **cannot** be recovered here.

A local, explicitly limited axis proxy is available without new physics. From the first active saved pilot02 map at **26.033 s**, form `C=GH*inverse(H0)*GH'`. Its z cross terms are

```
C_zx = -0.0046242703, C_zy = +0.0330928419.
C_xx = 0.0054076934, C_yy = 0.0934748059.
```

This is a **torque-cost/point-velocity metric, not a normal-force Jacobian**. For unconstrained local Level 2, `v_plus=v_target+inverse(I+w*C)*(vH0_plus-v_target)`. The planar axis approximately `(0.9904,0.1384,0)` cancels the first-order z cross term; the orthogonal axis approximately `(-0.1384,0.9904,0)` maximizes it. World-Y point motion is also far cheaper in this metric than world-X. This supports a physically distinct low-force direction bracket rather than scaling the same roughly `(0.85,0.527,0)` input again; it does not certify either axis's Fn response.

Concrete economical bracket, with default field unchanged: **one 0.20 N low-coupling opposing-axis probe first**, approximately `(-0.99,-0.14,0)` at the recorded positive-XY onset. Use the existing rank=`direction`, stationary-anchor recipe with **K=10 N/m, D=0, offset=0.020 m, ramp=0.20 s, hold=0.10 s**; total duration 0.50 s. The actual force will vary with motion and windowing. At 0.15/0.20/0.25 N the default weights are only **1.575/11.533/35.494**, versus about 959 at the failed 0.842 N peak. Only if its normal-force behavior is acceptable is the orthogonal opposing direction, approximately `(0.14,-0.99,0)`, worth a matching short comparison. Choose signs from the actual onset dot product; keep the point and phase fixed. This bracket screens coupling/quality and cannot spend 6.85 mJ in half a second at these observed point speeds.

For the requested third H profile, **D=20 rather than D=50 at phase 5 s is the more plausible inexpensive first damper check**, not a predicted success. The old unchanged pre-input baseline at that phase has planar point speed **10.2569 mm/s**, vertical **−3.5334 mm/s**. Holding that speed only for a work estimate gives:

|D Ns/m|force N|outgoing power mW|default field weight|opposing target mm/s|
|---|---:|---:|---:|---:|
|20|0.205138|2.104081|13.279|0.027217|
|50|0.512845|5.260202|422.945|2.157246|

D20 therefore reduces activation cost by about **32-fold**, with 40% of D50's uncorrected power. With ramp 0.4 s/hold 3 s, its constant-speed work estimate is only **7.154 mJ**; field slowing, HOCBF slowing or changed preceding history readily remove that margin. D50's larger apparent work budget is not evidence it preserves normal contact. Near zero vertical motion, the old full-cycle baseline's largest planar speed for `abs(vz)<1 mm/s` is only **5.944 mm/s**: low vertical coupling and rapid passive expenditure are competing phase requirements here.

Do not budget many multi-second active-QP runs to test this. A short first segment that establishes actual p, Fn trend, the HOCBF inner quantity `4*(B_H-theta_q)-p`, and reserve relative to power is more informative. On a plateau, if the inner condition holds and the measured reserve satisfies the conditional short-backup bound above, a longer hold has no demonstrated route to a guard. If the normal margin is already being consumed while H barely falls, reject that regime as an H-guard candidate. A low-K alternative can add opposing work but can also refill H when the spring relaxes; it is not an established escape from the bound. **I cannot justify a short, guaranteed human-guard-before-normal-failure C profile from the available source and rows.** Any successful mechanism must be identified in actual raw reserve/account data, rather than inferred from open-loop work alone.

## Causal reconstruction of A diagnostic_01b's raw guard

This append uses only the authorized `Ad` archive defined above, especially `run/ticks.json`, `run/physical_log.npz`, `run/events.json`, and the actual `executed_sources/`. No new native evaluation or experiment was performed. Physical-log SHA256 is `0f5ac243d6be11d049009da30d02e8c2274f1e489ced933da4f36d5fa3382b24`; ticks SHA256 is `e2aa309cc1be8e40f223de3b93c18ec5f797077a7e75582e6e3de177f79d86d5`.

**Finding: actual outgoing-power dynamics depart from the frozen affine HOCBF model. Primary slack and an invalid onset inner condition do not explain this run. Raw-versus-shaped threshold lag determines which guard fires first, but there is no rising reserve jump at the crossing. The demonstrated mechanism includes prior loss of table contact, so it is not evidence for a contact-quality-preserving C trigger.**

### Slack, inner condition and final rows

Define `h=B_H-theta_qp` and `psi=4*h-p_H`, in joules and watts respectively. For every source fast tick, model derivative is reconstructed directly from stored data:

```
delta = represented torque_Nm - nominal_Nm
model_lhs = qp.soft_model.value[0] + qp.affine_soft_A[0] @ delta
dp_model = model_lhs - 8*p_H(source)
dp_native_1ms = [p_H(source+1ms)-p_H(source)] / 0.001
```

The last quantity is an observed finite-interval derivative, not an exact instantaneous acceleration. Four native 0.25 ms rows lie in each last held-command interval. This avoids relying solely on a centered difference across a controller-update boundary. Native force/velocity reproduce the outgoing-power identity exactly.

All **845 solved QPs** between the actual onset and guard have `diagnostics.level1_optimum=0`. Human auxiliary slack is approximately **1e-8 W/s**, equal to the allowed lexicographic budget; controller slack is zero apart from negligible roundoff. Every saved `active_rows` list in those 845 solves is empty; the human soft row is active. Thus there is no observed positive primary optimum or binding named affine physical row driving this guard. The full hard Jacobian was not saved.

|Source s|H mJ|raw theta mJ|QP theta mJ|p_H mW|psi mW|dp_model W/s|dp_native_1ms W/s|
|---|---:|---:|---:|---:|---:|---:|---:|
|61.180|8.000000|1.150000|1.150000|approximately 0|+27.400000|approximately 0|—|
|61.650|4.354852|1.185578|1.154690|8.157242|+4.643405|−0.014055|−0.014192|
|61.748|3.489779|1.220388|1.155670|9.373968|−0.037533|−0.037646|+0.002859|
|62.049|1.208505|1.193883|1.158680|4.696039|−4.496740|−0.036771|−0.020318|
|62.050|1.203816|1.193883|1.158690|4.675721|−4.495216|−0.036684|−0.020289|
|62.051|1.199148|1.191677|1.158700|4.655432|−4.493639|−0.036596|−0.020260|
|62.052|1.194500|1.191677|1.158710|4.635172|−4.492010|−0.036509|−0.020231|

The first negative **fast-tick** psi is at **61.748 s**, `ticks.json[869]`; initial psi is valid and strongly positive. The final four Track records are indices **1170–1173**; index **1174** is the raw human Brake at 62.053 s, with no new QP. The last four actuator-box margins are all at least **0.149974 Nm** in the saved correction coordinates. Last-tick actual slew peaks at only **3.665 Nm/s**; the approximately 0.296 Nm correction relative to nominal must not be mistaken for a slew-bound event.

At 62.052 s the saved nominal human lhs is **0.7982704386 W/s**, corrected by `A_H*delta = −0.7976977831 W/s`, leaving **0.0005726555 W/s** against `16*h=0.0005726455 W/s`. The affine row therefore satisfies its stated budget. The native finite-interval lhs is instead **0.0168502667 W/s**, about **29.4 times** that RHS. The native-versus-model derivative gap is **0.0162776112 W/s**; a first-native-substep forward estimate gives a similar gap, approximately **0.01642 W/s**. This is not explained by 1e-8 slack or by the shaping contribution `4*theta_q_dot<=0.00004 W/s`.

There is also substantial modeled actuator authority left: minimizing the saved last human affine lhs over the actuator box alone gives **−2.129912 W/s**, far below the RHS. That is an optimistic box-only bound, not a proof respecting all other rows, but it confirms that forced actuator-box slack is not the recorded explanation. Exact last `A_H` is stored at `ticks.json[1173].qp.affine_soft_A[0]`; it is approximately `[-.524636,1.031342,1.241173,1.198241,-2.081401,2.221012,2.018741]`.

### Contact dynamics and threshold ordering

The actual local row freezes generalized contact torque under the nominal request, then uses `J*M^-1` as its torque sensitivity: `Ad/executed_sources/dual_fast_step.py:321–360`, `spring_hand.py:168–196,199–224`. The approximate predictor changes the normal contact time constant (`dual_fast_step.py:160–166`). Accepted native candidates are checked for physical/account floors, not for a true-plant HOCBF derivative inequality (`demo_qp.py:92–108`; `dual_fast_step.py:273–319`). Consequently a native floor-safe candidate can legitimately continue spending H faster than this soft model predicts.

The temporal association is specific. Native Fn first falls below **5 N at 61.238 s**, with H still **7.918605 mJ**, and reaches **zero at 61.261 s**, with H **7.813162 mJ**. At 61.650 s Fn is zero, reference rate is zero, normal position blend is one, and modeled/native derivatives agree to within roughly 0.00014 W/s over the next millisecond. Contact returns at about **61.65275 s**. By first negative psi, Fn is **2.647063 N**, and the derivative gap is **+0.040505 W/s**; at 61.800 s Fn is **3.442610 N** and the gap remains **+0.036574 W/s**. At the last Track tick Fn is **5.974592 N**, with contact-model-stable flag still false and reference rate zero.

This supports **contact-response/model sensitivity mismatch during recontact** as the mechanism that invalidates the ideal inner-cone argument. The stored rows cannot isolate how much comes from frozen contact sensitivity versus predictor calibration and sampling; that would require unavailable stencils or additional evaluations. They do establish the native/affine rate discrepancy itself. After psi first becomes negative, the robot actually spends a further **2.299906 mJ** before the raw guard, out of **6.810127 mJ** total pre-guard outgoing work.

Packet 118 is sampled at **62.049 s**, delivered at **62.051 s**, and changes raw theta **downward**, from **1.193882981 to 1.191677222 mJ**. It is 4 ms old at the guard. Thus a reserve jump upward does not cause this crossing. The final native millisecond spends **4.627614 µJ**, taking H from 1.194500341 to 1.189872727 mJ across the unchanged raw threshold. At dispatch raw-minus-shaped theta is **32.967222 µJ**, so shaped headroom remains **31.162727 µJ** while raw headroom is **−1.804495 µJ**. Threshold lag explains the earlier raw guard; continued actual expenditure comes from the already-broken inner condition and rate-model discrepancy.

### What this implies for a lower-K rising anchor

For a planar anchor retreating opposite a still-positive point velocity u, plateau D=0 and stiffness K,

```
F_dot = K*(u + anchor_retreat_speed)
p = F*u
p_dot = F_dot*u + F*u_dot.
```

The original HOCBF already includes this anchor-rate term. A gradual force increase is therefore **not an independent escape from an exact feasible zero-slack HOCBF**. It also cannot spend H once the point has stopped. Reducing K reduces positional stiffness, but achieving the same required work at the same speed still requires the same force-time area.

For an explicit work-only scale, assume actual opposing speed remains 10 mm/s, force rises linearly from 0.10 N, and allow 2.5 s of full-contact plateau. Spending 6.85 mJ requires force to end at **0.448 N**. With **K=10 N/m**, initial opposing offset **10 mm** and anchor retreat **3.92 mm/s** produce that nominal force ramp; with K=5 the required retreat is **17.84 mm/s**. These are declared-anchor examples, not predictions of the responding robot. At 0.448 N the unchanged field already has weight **294.666**. If actual speed is only 6 mm/s, the same work/time requires **0.8133 N**, weight **936.233**, close to the force regime that caused pilot02's normal-quality failure. Smooth activation windows increase the time or force needed.

If keeping force at or below 0.30 N, at least **22.83 mm of actual opposing travel** is needed to spend 6.85 mJ. At speed bounded by 6/10/15 mm/s, even the ideal constant-force lower bounds are **3.806/2.283/1.522 s**, before slowing and ramp losses. The earlier low-force short probes can screen contact coupling; they cannot establish that work budget.

The needed evidence for a plausible trigger is consequently specific:

1. **A forcing-rate/authority conflict while physical rows remain feasible**, demonstrated by positive primary slack before normal-quality failure; or
2. **A genuine native-versus-model inner-condition violation while contact quality remains acceptable**, with enough measured outgoing work to reach the raw threshold; or
3. **A delivered reserve increase through current account headroom**, with a feasible same-input backup, explicitly distinguished from account depletion.

Only the second mechanism is evidenced in A, and it occurs after unacceptable contact loss for the intended C demonstration. A supplies no positive-primary-slack example and no contact-preserving guarantee for any lower-K C profile.

For inexpensive screening, the existing saved row/actuator-box data provide a useful necessary check: with human row coefficients a and box `[lo,hi]`, `max(0, value_H + sum(a_j*(lo_j if a_j>=0 else hi_j)) - 16*h)` is a lower bound on unavoidable human slack. A positive value identifies an actual modeled authority conflict; a zero value proves nothing about the full constrained problem. A lower-K rising-anchor candidate is worth extending only when its short prefix shows one of the three mechanisms **before** Fn quality is lost. A slow ramp with zero primary slack, valid native psi, shrinking R and acceptable but declining speed is evidence against blind extension. I cannot infer a viable human-guard-before-normal-failure profile merely by replacing A's K=400 with a smaller K.

## Immediate causal clarification and latest C slot evidence

The compact C export `results/track-compliance/outputs/force_field_v1/advisor_three_pushes/A_reference/guard_causal_ticks.json` records the same A ticks-source SHA256 used above. Its `soft_model.value[0]` is the **nominal** lhs, not the solved lhs. At 62.052 s, `8*p_H=0.037081372 W/s`; nominal lhs `0.798270439` therefore implies nominal model derivative `+0.761189066 W/s`. The stored gradient correction `A_H*delta=-0.797697783` changes the solved model derivative to `-0.036508717 W/s`. Only after this correction is the comparison with native derivative meaningful. Native derivative over the next held millisecond is `-0.020231106 W/s`, so the solved native lhs is `0.016850267`, versus modeled `0.000572655 W/s`. This is direct evidence of an executed/native rate gap while the QP satisfies its approximate row; positive Level-1 slack is unnecessary for the observed A guard.

Even the reserve's decline does not prevent this actual crossing. Between 62.049 and 62.052 s, H falls by **14.004456 µJ** while the delivered threshold falls by only **2.205760 µJ**. Raw headroom consequently shrinks from **14.621815 to 2.823119 µJ**. The next millisecond spends **4.627614 µJ** and crosses the unchanged raw threshold. The ideal continuous barrier calculation is not an implemented blocking theorem for these native dynamics.

New read-only C evidence separates the current strong-input failure from that A mechanism:

- `exploration/D20_default/D20_short/run/`: actual onset 28.181 s, stopped at 28.580 s; **Fn 0–9.988586 N**, peak human force **0.165360 N**, outgoing work **0.342624 mJ**, H minimum **7.657376 mJ**. All 206 active-field QPs have zero Level-1 optimum and no active human soft row. At the last source tick, psi is **+24.699024 mW**, solved human lhs **−0.008272 W/s**, RHS **+0.104076 W/s**. This is contact-quality failure long before human HOCBF reserve protection becomes limiting. Physical-log/ticks SHA256: `a06a38379460293265fdb320da65035b174e173b560337386d61977ae4804f02` / `d9dce083b90579f944b5766f7ef70c7403549772603c553b4e050a2f0ca3f776`.
- `exploration/medium_screen_default/M04_K40_z05/run/`: the saved full medium window **25.981–26.681 s** has **Fn 8.803127–13.706714 N**, peak human force **0.754646 N**, signed outgoing work **−1.784759 mJ**, H minimum **7.998458 mJ**. Its 588 active-field QPs have zero Level-1 optimum and no active human soft row. This supports retaining M04 as a default-field medium candidate, independently of the still-unsolved strong H-depletion requirement. Physical-log/ticks SHA256 at readback: `6b2270452addf0bbcb2bb019b7dced79754a80d4e67b8e8cba51dfb4cd8e3c63` / `325044ad74fa07b06e9726694b54576b20221cbd1447fdb370fdfd424cccc58f`.

The D20 OFF control had no saved post-onset native window at this readback, so its causal conclusion remains pending. If identical pre-input state/recipe produces preserved contact OFF and failed contact ON, one separately declared lower C field weight is a justified configuration to assess; no guard, budget or physical-row revision is needed. If OFF also loses contact, a field-only attribution is unsupported. A single fixed weight **100** is a conservative first alternative within the user's 1–100 allowance because it reduces field cost tenfold while retaining more medium response than weight 10. This is advice, not an executed result. A changed weight must be bound consistently into controller/configuration/certificates and the final continuous run; default M04 results cannot simply be relabeled as evidence for another weight.

## Architecture review closed: matched causal evidence and selected demo variant

The completed `D20_DEFAULT_CAUSAL_OFF.json` supersedes the preceding pending-OFF statement. I independently checked all four recorded source hashes, the byte-identical ON/OFF `inputs.json` files, and **20,776 pre-activation native samples across all 12 listed physical/action/account channels**. They match exactly through the boundary at first active field time **28.374 s**. Causal-report SHA256: `31c486f5284077769b6d831969a8c82336f80c7204a4ff515353c03d437a355e`.

|Common observed interval ending 28.580 s|Default field ON|Field OFF|
|---|---:|---:|
|Native Fn range N|0–9.988586|9.928091–9.988586|
|Actual outgoing work mJ|0.342624|0.479484|
|Minimum H mJ|7.657376|7.520516|

This establishes a **causal quality failure of the tested default-field D20 protocol**, before human-reserve exhaustion, against the same viable passive input OFF. It does not establish impossibility for every default-field input. Combined with the other saved default-field failures, it supports the user's authorized choice of a separately declared demonstration gain rather than a guard, budget or protection change.

The selected variant is **fixed field weight 10**, with gain **0.01 m/s/N**, deadband **0.1 N**, full activation **1 N** and target-speed cap **0.04 m/s** unchanged. `exploration/fixed_w10_ON/run/config.json` and `fixed_w10_OFF/run/config.json` independently compare equal except for `force_field.enabled`. All **158 frozen source entries** still match `SOURCE.json`. This is a declared demo configuration; the source default remains 1000. My earlier suggestion of weight 100 was screening advice, not a required setting or a finding against the user's selected weight 10.

The selected continuous recipe uses the original weak input, a new rank-one full-3D medium (`K=60`, `D=3`, offset 20 mm, direction proportional to `(0.21,0.934,0.292)`), and a finite planar D20 strong input requested at relative 6 s with 0.4 s ramps and 8 s hold. It is a new protocol, not an exact ablation of M04. ON/OFF recipes and expanded configurations explicitly record the variant.

A read-only check of ON's first **0.359 s** of medium execution, **25.981–26.340 s**, reproduces **Fn 9.453904–10.002772 N**, force peak **1.071871 N**, H minimum **8 mJ**, and final material-point velocity approximately **(3.837,9.709,2.224) mm/s**. The main agent reports a clean completed OFF medium and subsequent strong-input progress to approximately **H=4.05 mJ at 30.44 s** with Fn near 10 N; the contemporaneous saved OFF progress read by this review is **30.490 s, Track, H=3.847775 mJ**. These are actual partial observations, not evidence that the ON strong input has reached its guard or that either complete mission has passed.

The architectural conclusion is now supported without treating the ideal continuous HOCBF bound as an implemented veto: the actual A guard is explained by the saved nominal-plus-gradient row and native derivative discrepancy; default C's tested strong-input quality failure is causally isolated; and the selected lower demo weight preserves the recorded guard/ledger/physical source package. **Weight-10 human-guard-first Brake, finite executed backup, stopped Yield and recovery remain final-execution questions.** They require the selected continuous actual history, not extrapolation from OFF depletion, a successful medium prefix, hypothetical tails or combined pilot fragments.

This closes the architecture/planning review. Previous sections retain their time-stamped evidence and conditional estimates; the causal OFF and selected-configuration findings here are the latest assessment. Final independent causal QA is reserved for the user's subsequent request. Only this review was appended; no simulations, new experiments, source/harness edits, installs, commits or publication were performed by this reviewer.
