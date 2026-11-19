# Strong-push continuation boundary and validated fixed mass-damping profile

The C8 first attempt uses the unchanged initial b_E = 3 J and B_H = 4.2 mJ,
with absolute E_c upper cap 9 J. Its actual 200 mm circle, weak/medium/strong
inputs and original model/limits are preserved. This document distinguishes
its actual valid fallback from a separately validated alternative Brake.

## Exact first rejection

At **61.310 s**, actual banks are **3.718415932 J / 1.798700637 mJ**; raw
thresholds are **0.056135757 J / 1.286854516 mJ**. Neither raw guard fires.
The ten proposed QPs all solve and pass native one-step prefixes (largest
correction 0.285847 Nm), but their **61.320 s** joint successor has no valid
continuation in the original duration set. All five common joint-quintic
candidates 80/120/160/240/320 ms exceed the original **0.2 m/s tool-speed cap**.
The earliest original 80 ms failure is at **61.338 s**, 0.200070150 m/s, with
unchanged 1e-7 comparison tolerance. This is not human-budget exhaustion,
QP infeasibility, solver failure, or a claim that all physical policies fail.

`stage8_capacity_boundary_probe` reconstructs **152,520** past native q/v samples
bit-for-bit, with **zero nominal requested-torque error**, preserving actual
controller/FT memory, previous torque, known material-point input and cap 9.
All ten unissued commands and all five failures reproduce exactly. The source
remains unchanged; the actual supervisor dispatches a valid stored suffix and
reaches ordinary fixed Yield at **61.391 s**, stopped-entry joint speed
0.011419943 rad/s. The first attempt subsequently performs its own paid Recover;
this rejection must not be relabeled as its desired H-guard transition.

At the unissued successor, measured tool velocity is
`[0.047305853, 0.050900196, 0.008601759] m/s` (norm 0.070019026 m/s), and actual
acceleration is `[1.003543591, 1.865681834, 0.453798301] m/s²`.
Native table contact opens at 61.327 s and remains open through the rejected
prefix. The joint inverse-dynamics/constraint-force feedforward and original
slew processing have a largest request/applied gap 8.386441 Nm at 61.337 s.
Contact-release and actuator-limited tracking therefore matter; an ideal joint
quintic is not the actual plant trajectory. Contact force stays below 15 N.

Three explicitly authorized shorter same-family candidates are tested through
the same actual full-cache gate, after the original five:

| Duration | Maximum tool speed | First outcome |
|---:|---:|---|
| 60 ms | 0.180259 m/s | Stopped-entry joint speed 0.308982 > 0.030 rad/s |
| 40 ms | 0.157222 m/s | Stopped-entry joint speed 0.290928 > 0.030 rad/s |
| 20 ms | 0.138077 m/s | Stopped-entry joint speed 0.714283 > 0.030 rad/s |

None is admitted, and no physical gate is relaxed. Larger request/applied gaps
(14.59, 19.86 and 27.71 Nm respectively) accompany the short-stop tracking error.
These are finite chosen-family failures, not a physical-impossibility proof.

## Alternative fixed Brake using the existing mass-damping law

The user authorized a better verified fixed braking strategy within the PDF's
alternative-deceleration clause. A worker-local component experiment uses
**exactly the existing requested_yield_torque** during Brake:
`tau_request = qfrc_bias - 20 M(q) qdot`.
No gain, requested-torque channel, amplitude/slew processing, contact law,
force/velocity/geometry limit, floor, input or initial balance is changed.
Unlike the rejected inverse-dynamics profile, it does not cancel the native
constraint/human/passive forces in a feedforward stop request. Actual dynamics
are always integrated; no desired velocity is imposed.

Commands remain **Brake** for a predeclared finite duration. Strict Yield is
admitted only after actual largest joint speed <= 0.030 rad/s, independently
evaluated outgoing human power <= 1e-7 W, and complete original-model
Brake/fixed-Yield validation. Positive human work before that entry is retained
in the Brake reserve. The original quintic's 1 mm/s active-point velocity was
a target for its endpoint, not an additional hard human-point speed bound;
actual point velocity, sign and global physical bounds remain checked.

The declared duration order remains 80/120/160/240/320 ms. The first four
mass-damping candidates fail actual stopped-entry tests (largest speeds
0.171470, 0.093335, 0.057833 and 0.033979 rad/s). **320 ms passes** both the
preview and the **complete final reactive-program certificate**, including all
ten original proposed commands, one held 1 ms command, Brake and 2.5 s of the
exact same fixed piY under the unchanged later upward spring-damper push.
Its conditional secondary input is regenerated from the selected verified
entry/point by the existing procedure; a preview alone is never admission.

| Full isolated certificate | Measured result |
|---|---:|
| Strict fixed-Yield entry | 61.641 s |
| Actual stopped-entry largest joint speed | 0.028436600 rad/s |
| Entry human-point speed / outgoing power | 3.235404 mm/s / -1.357265 mW |
| Maximum tool speed / contact force | 0.129217631 m/s / 11.595293796 N |
| Minimum b_E / B_H | 3.696060908 J / 0.892566615 mJ |
| Whole prefix+tail paired R_E / R_H | 22.355023912 / 0.906134023 mJ |
| Maximum positive sampled Yield p_H | 1.50624e-10 W (limit 1e-7 W) |
| Integral of positive Yield p_H | 8.22595e-13 J |
| Largest ledger closure residual | 1.78e-15 J |
| Live source mutation | None |
| Component study wall time | 3.68 s |

These paired reserves come from **one** realized trajectory and all prefixes,
including the actual signed Brake work, queue, caps and overflow. They are not
separate per-account optimizations. The measured R_H plus unchanged eta_H is
2.056134023 mJ, above the original source B_H, providing a physically grounded
reason that this new policy may produce an earlier raw H guard. This is **not a
claimed full-run transition**: a new actual run must validate packet delivery,
shaped thresholds, guards, continuation acceptance and all applied trajectories.

The experimental override exists only inside the isolated worker, is restored
in `finally`, and never modifies the running first-attempt policy or process.
Production use requires an explicit selectable strategy configuration included
in certificate/config identities. Legacy quintic behavior remains selectable.

## Reproduction and artifacts

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.stage8_capacity_boundary_probe --source results/stage8_200mm_capacity_20261118/capacity8_attempt1 --out results/NEW_capacity_boundary
$PY -m kuka_table_sim.stage8_capacity_boundary_probe --short-family-from results/NEW_capacity_boundary --out results/NEW_short_brakes
$PY -m kuka_table_sim.stage8_capacity_mass_brake_probe --anchor results/NEW_capacity_boundary --out results/NEW_mass_damping_brake
```

Under `results/stage8_200mm_capacity_20261118/`:

- `capacity8_attempt1_failure/`: exact source/controller and unissued successor
  snapshots, original ten commands, all five raw native failed traces, requested
  versus actual torque and matched rejection metadata.
- `capacity8_attempt1_short_brake/`: three shorter rejected profiles and
  `boundary_profiles.png` (raw data, no smoothing).
- `capacity8_mass_damping_brake/`: full selected original-model certificate,
  commands/known-input program, complete trial outcomes and `comparison.png`.
- Compact evidence is in the adjacent
  `evidence/capacity8_brake_boundary_and_mass_profile.json`.

The comparison plot is an independent component certificate, not an actual
uninterrupted replacement video. All evidence is finite deterministic native
substeps; unrestricted-human, uniform/intersample, realtime and hardware
certification are not claimed.

## Optional production strategy regression

The strategy is now explicitly selectable with
`BrakeConfig(strategy='yield_damping')`,
`DemoConfig(brake_strategy='yield_damping')`, and the study CLI
`--brake-strategy yield_damping`. The default remains `joint_quintic`.
The strategy flag is included in `RouteIdentity`'s full Brake configuration
hash; a proof cannot be reused under the other policy flag. Both preview and
final certificate use the same selected strategy/duration.

`tests/test_stage8_capacity_brake_strategy.py` passes **5 tests in 4.03 s**.
Its compact trusted fixture under `tests/fixtures/stage8_capacity_boundary/`
contains the exact 61.310 s actual state/controller, cap 9, ten original
candidate commands, known input and hash provenance. The tests verify:

- Default quintic requested/actual commands and native q/v, actuator torque,
  force and balances are **byte-for-byte identical** to the pre-extension
  rejected 80 ms trajectory.
- The actual production cache rejects the four short mass-damping entry
  attempts, then admits the complete reactive 320 ms Brake/2.5 s Yield route.
- Every one of the **2,820 Brake and Yield requests** equals the existing
  `requested_yield_torque` exactly; no changed gain or torque accounting.
- Actual amplitude/slew, tool/joint speed, force, physical floors, cap 9,
  signed paired reserves, Yield power, closure, configuration identity and
  source immutability all pass.

A separate actual-production certificate export confirms **every numeric
native trace array is bit-identical to the isolated experimental certificate**;
its values above are unchanged. It takes 3.45 s wall time and is recorded at
`results/stage8_200mm_capacity_20261118/capacity8_mass_damping_brake/production_regression.json`
(with a compact committed copy in `evidence/mass_brake_production_regression.json`).
This is the gate before a separately reported uninterrupted strategy variant.

```sh
$PY -m pytest tests/test_stage8_capacity_brake_strategy.py -q
$PY -m kuka_table_sim.stage8_200mm_study --available-capacity-J 8 --brake-strategy yield_damping --maximum-s 180 --out results/NEW_capacity8_mass_damping_full_run
```
