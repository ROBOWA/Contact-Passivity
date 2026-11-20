# C final evidence audit: common Track, rejected proposal and actual force

S3 has a measurable active-force Track response, but much of its fixed-normal
displacement gain reverses before Track ends. S4's positive interaction travel
belongs to stored Brake/Yield fallback, not the Track field cost. Neither case
demonstrates stable task-preserving compliance or resumed Track.

This audit uses only the existing four runs and deterministic private replays.
Simulation source remains `ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3`;
reviewed report parent is `8ab656ea6d8b8a4d64dde6cb2521bdba7dad7611`.
Pinned A remains `7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96`, originally
integrated over baseline `6b62dceb57038b110c29d8154105f8b19ead8207`.
The new report/audit-only commit is recorded in output `COMMIT.json`.
No simulation source, execution policy, parameters, priorities or budgets change.

All artifact paths below are relative to
`results/track-compliance/outputs/force_field_v1/behavior_pairs/`.
The [full interaction results](BEHAVIOR_PAIRS.md) and their raw inputs,
metrics, plots and hashes are preserved. `S3_normal` means **normal ANCHOR
OFFSET** (0,0,1); its isotropic full-3D spring law does not impose a fixed
world-normal realized force. Each arm's current force determines its own target.

## Identical native clocks before ON leaves Track

Common intervals are half-open native-clock windows; all included rows in
both arms are Track. Sampling is .00025 s. Point displacement sums actual
material-point position increments, including the endpoint reached by the last
Track step. Fn and velocity use included start-of-native-step samples.
Signed travel is `sum(dt * dot(vH, fH/||fH||))`, with zero contribution at
exactly zero force. Fixed displacement projects point increments on the declared
input-offset direction. Target RMS is the three-component velocity error.

| Pair/arm | Common clock [start,end) s | Duration s | Signed travel mm | Fixed-offset displacement mm | Target RMS mm/s | Peak actual table Fn N |
|---|---|---:|---:|---:|---:|---:|
| S4 OFF | [60.879,61.319) | .440 | -.783165 | -.329594 | 16.572644 | 9.987613 |
| S4 ON | same | .440 | -.397475 | -.306852 | 15.229842 | 14.485796 |
| S3 OFF | [60.879,62.529) | 1.650 | -4.119869 | -5.494159 | 15.579786 | 9.987613 |
| S3 ON | same | 1.650 | -2.007828 | -5.369121 | 27.176916 | 12.145376 |

Source starts at 60.879000000199675 s. Exact exits are
61.319000000201775 and 62.52900000020755 s. The second common window starts
at prescribed input onset 61.18100000020111 s. These .138/1.348 s windows
have the same signed travels and Fn peaks as above. OFF/ON fixed displacements
are -.110246/-.087503 mm (S4), -3.128367/-3.003329 mm (S3); RMS errors
are 17.022460/12.393751 and 16.076508/29.417654 mm/s, respectively.
All-clock RMS includes motion while the diagnostic target is zero; the actual
field cost is wholly absent when inactive. It does not impose zero-velocity
damping then. All-clock travel also includes low, sub-deadband forces.

| Pair | TCP displacement OFF / ON over full common clock, xyz mm | Reference phase advance OFF / ON rad | TCP ON-minus-OFF norm at cut mm | Last Track phase gap ON-minus-OFF rad |
|---|---|---|---:|---:|
| S4 | (9.146345,-1.168764,.002092) / (9.117745,-1.082945,.090354) | .091944 / .091944 | .126384 | 0 |
| S3 | (14.627130,-1.050870,.086011) / (9.594571,-1.202693,.439495) | .147062 / .103254 | 5.047242 | -.043808 |

Phase advance is last minus first included native reference-phase sample,
without extrapolation. For input-onset windows it is .028693/.028693 rad
(S4) and .083811/.040003 rad (S3). The terminal TCP gap is the same for
either start because both arms match before activation.

## Active masks are distinct from clock windows

Own-active means the arm's actual human-force norm >.1 N. Intersection means
both arms exceed .1 N at the **same native clock index**. Each arm still uses
its own instantaneous force direction and target on that intersection.

| Pair/mask | Duration s | Signed travel OFF / ON mm | Fixed-offset displacement OFF / ON mm | RMS OFF / ON mm/s | Fn peak OFF / ON N |
|---|---:|---|---|---|---|
| S4 shared intersection = both own masks | .081750 | -.512449 / -.126759 | -.062781 / -.040038 | 17.380702 / 8.499547 | 9.971644 / 14.485796 |
| S3 shared intersection = ON own mask | 1.185500 | -3.545910 / +1.834149 | -2.592418 / +2.532078 | 16.867649 / 8.680748 | 9.969296 / 12.145376 |
| S3 OFF own mask | 1.195000 | -3.557533 / — | -2.603445 / — | 16.805113 / — | 9.969296 / — |

S4 active span is [61.237250000201385,61.319000000201775).
S3 intersection/ON span is [61.23550000020138,62.42100000020704);
OFF alone remains active until 62.43050000020708. For any gapped mask,
selected increments are summed without bridging omitted intervals.
`final_evidence_audit/COMMON_TRACK.json` contains every mask's TCP, phase,
three-component displacement, exact spans, durations and mode counts;
`COMMON_TRACK.csv` and `*_common_masks.npz` provide compact readbacks.

The S3 shared-active fixed-normal ON-minus-OFF gain is 5.124496 mm, but
the net gain by Track exit is only **.125038 mm**. ON's input-onset window
contains -5.535407 mm of fixed-normal motion outside its active mask. This
release/low-force counter-motion must accompany the favorable active-window
result. S4's complete interaction +.742439 mm remains split into Track
-.126759, Brake +.454680 and Yield +.414518 mm. The common-Track audit
credits none of that later positive fallback travel to the Track field cost.

## Exact S3 first rejected proposal

The actual last accepted Track tick at 62.528 s is causally replayed from
the augmented committed snapshot. Native q, qvel, actual human force, torque
and E/H balances match every replayed actual row **exactly**. History includes
the derived previous actuator force as well as native/controller/hand state.

Actual rejection root 62.52900000020755 s has snapshot SHA256
`66bfbb24e30ee3da8f4ce7311b370110aa9d6a1749c7c981eb78b824603a325f`.
Its first prospective Track command solves nominally and passes its native
one-step check. That command was **not actually executed**. Its joint2
command is -56.68731797011879 Nm versus actual first Brake -56.387317970118794
Nm, a .3 Nm difference. Privately advancing that exact prospective command
produces the failed hypothetical node at 62.53000000020756 s, snapshot SHA256
`3b27cba326e86207215826e8e5b8954ad177a50d5a42fa4f5fb28353a05622d7`,
identical to the original saved failed candidate. At that same clock the actual
Brake branch already differs by 7.943154e-8 rad / 1.271188e-4 rad/s in
maximum joint position/velocity components.

The exact saved failed nominal, field/objective matrices, soft model,
actuator boxes and theta are reproduced. Root theta is
(.047560936166282416,.001150259254976315) J; after the original 1 ms
shaping update it is (.047560936166282416,.0011502492549763151) J.
Result is again `qp_hard_infeasible` / `hard_affine_infeasible`.
The full original hard/actuator LP is infeasible even before Level1 rows.

A numerical deletion diagnostic retains this conflicting set (joint numbers
below are human 1-based; suffixes in stored names are original 0-based):

| Original rows in delta-torque coordinates | Meaning |
|---|---|
| `slew_plus_Nm:0, :3, :5` | joint1/4/6 upper slew |
| `slew_minus_Nm:1, :2` | joint2/3 lower slew |
| `joint_speed_plus:25` | fourth native substep, joint5 positive speed |
| `joint_speed_minus:27` | fourth native substep, joint7 negative speed |
| `force_endpoint_upper_N:3` | fourth held-command endpoint, affine Fn <=15 N |

Amplitude bounds are included in the full LP but unnecessary in this retained
set. The force row's upper value is -41.73094709766884 N: the hypothetical
nominal predictor's endpoint Fn is 56.73094709766884 N. That prediction is
neither the later actual Brake pulse nor an executed force measurement.
Removing each retained row makes the **remaining subset** feasible, with saved
witnesses; this does not claim the full problem is feasible after each removal.
The nonnegative row combination has coefficient cancellation residual
4.269046e-19 and weighted upper -.0159522259233 (including original tolerances,
-.0159522250571). Its mixed row units are not an energy measurement.
This is a numerical deletion-irreducible conflicting set, **not a formal IIS**
or a native/hardware impossibility claim. No diagnostic witness is dispatched.

`S3_REJECTION_REPLAY.json` records exact history/config/controller/input hashes,
nominals, source and original evidence hashes, rows, multipliers and witnesses.
`S3_actual_root.npz`, `S3_rejected_hypothetical_node.npz` and
`S3_original_hard_affine.npz` preserve augmented snapshots and full matrices.
All are in `final_evidence_audit/`; file SHA256 values are in its READBACK.json.

## Actual table force and modes, separate from the rejected branch

| Actual sample/event | Native clock s | Mode | Table Fn N |
|---|---:|---|---:|
| Last accepted Track control tick | 62.52800000020755 | Track | 0 |
| Last actual Track native row | 62.52875000020755 | Track | 0 |
| Rejection root / first actual Brake row | 62.52900000020755 | Brake | 0 |
| Last sample before first >15 N | 62.53050000020756 | Brake | 0 |
| First sampled >15 N, also actual peak | 62.53075000020756 | Brake | 61.11872621449434 |
| Yield begins | 62.770000000208704 | Yield | 0 |
| Recover begins | 62.850000000209086 | Recover | 0 |
| Final actual native sample | 62.94975000020956 | Recover | 0 |

Current human force is zero at all these listed samples; the pulse is **table
normal contact force**, not human force. A continuous crossing is only bracketed
by the .530500/.530750 samples; no interpolation is asserted. All 66 over-15
rows are Brake in [62.53075000020756,62.54725000020764), duration .0165 s.
Track does not resume in the observation. `S3_FORCE_CHRONOLOGY.json` records
actual forces, actuator commands, E/H banks and complete mode transitions.

Pinned A's selected policy keeps predictor force/endpoint-upper rows hard;
native truth/backup checks omit those two upper-force verdicts when
`native_force_upper_advisory` is selected. Other original checks/accounting
remain active. See `FastReplay.hard_values` in
`kuka_table_sim/dual_fast_step.py:285-315`, policy diagnostics in
`kuka_table_sim/contact_policy.py`, and actual diagnostic attachment in
`dual_fast_step.py:454`. A prospective hard-affine failure and an actual
stored-fallback force pulse can therefore coexist. **`prefix_verified` does
not certify an actual 15 N force bound.** No controller protection is changed
by this audit.

## Checks and provenance

`scripts/final_c_evidence_audit.py` verifies all frozen simulation sources and
prior raw/derived/snapshot/input hashes, paired clocks/modes, actual force
directions and OFF/ON targets, masks and table travels. It exactly replays the
root and rejected node, reproduces original infeasibility and independently
reads back row-removal witnesses/multipliers in original units/tolerances.
The existing PNG/PDF plots were visually checked: both show actual tableFn
and the 15 N reference; their hashes and full interaction tables are unchanged.
The new audit passes; unchanged full regression tests are not repeated.
Logs: `results/track-compliance/logs/final_evidence_*.log`.
Output `COMMIT.json`, `VALIDATION.json`, `RECEIPT.json` and `MANIFEST.json`
bind report/audit HEAD, simulation source, request/turn and all artifacts;
the prior root provenance/report is retained under
`provenance_revisions/pre_final_evidence_audit/`.

Request `track-c-final-evidence-audit-20261119-04`; task/receipt
`8eab4fbf-98b9-457d-9fc7-2c446f00f305`; turn
`01a1f739-82e4-7973-a2b2-98015e25f35f`; session
`01a1f63b-981f-7361-b0d2-6662ddf847fa`, project research, C only.
Audit ends here without new behavior experiments.
