# Two C full-3D ON/OFF pairs: bounded actual behavior evidence

The new field produces measurable force-directed motion, particularly at S3,
but this study does **not** establish stable task-preserving compliance or
successful task recovery. S4's positive travel comes from the stored Brake/Yield
fallback. S3 moves along the force while in Track, then loses the task after
release, rebounds, and reaches 61.12 N actual table force during Brake under
A's advisory native upper-force policy. Higher weight is not justified by
these results without addressing the observed limits and transitions.

The final [common-Track and rejection audit](FINAL_EVIDENCE_AUDIT.md) uses
identical clocks ending at ON's first Track exit. S4's force-active Track
travel is negative in both arms (-.512449/-.126759 mm OFF/ON); its later
positive travel belongs to Brake/Yield. S3's shared-active Track travel is
-3.545910/+1.834149 mm, but release counter-motion leaves only +.125038 mm
ON-minus-OFF fixed-normal point displacement at Track exit. The exact original
S3 rejected hypothetical node is reproduced; the later actual 61.118726 N
Brake pulse is a different continuation. Full interaction-window results below
are preserved alongside these narrower comparisons.

## Exact source, review fix and execution scope

The four runs use committed source
`ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3`, parent C checkpoint1
`4742f3484cc3e72c6cb715c7b6abd0775036d38c`. The pinned integrated A ancestor is
`7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96`; original common baseline is
`6b62dceb57038b110c29d8154105f8b19ead8207`. The final report commit and exact
artifact hashes are bound by behavior_pairs/COMMIT.json and MANIFEST.json.

Before freezing experiment source, review's floating-point finding was
reproduced with a native zero-Level1-slack, nonzero-nominal/nonzero-g candidate
strictly inside its slew box. Recorded versus represented-command cost differed
by one ULP (1.6940658945086007e-21), causing exact validation failure. Producer,
realization and validator now share the represented commanded-torque-minus-
nominal convention. Raw solver delta/objective remain diagnostics; no identity
or physical tolerance was loosened. The counterexample test failed before the
correction and passes afterward. REVIEW_FIX.md contains its exact fixture.

Pre-freeze regressions: **276 passed, 1 skipped**. Final focused checks:
**55 passed, 1 skipped**, overlapping the regression set. The skip is the
pre-existing optional archived Stage9 late-source fixture absent in C. Actual
native tests verify configuration continuity through the full Brake/Yield
dispatch and a Recover controller replacement. Both behavioral ON runs also
actually dispatch Recover with that configuration intact.

All output below is under:
`results/track-compliance/outputs/force_field_v1/behavior_pairs/`.
Logs are in `results/track-compliance/logs/behavior_pairs_*.log` and
`force_field_review_*.log`. `PLAN.json` freezes all 156 controller modules and
the study runner, configs, deterministic seed=None and input hashes. Each worker
checks source before and after execution. No source changed during any run;
there were at most two workers, each bounded at 900 wall seconds. All four
workers exited zero without timeout. Observation completion, prefix verification
and full-mission success remain separate fields.

## Matched protocol and actual results

S4 uses A's explicitly hash-checked S4_D1 anchor/controller history and normalized
world offset (1,-2,3); S3 uses A's S3_D3 source/history and world offset (0,0,1).
Each OFF/ON pair has bit-identical initial physical state, previous torque,
controller history except the field configuration, and settled banks. Both A
anchor copies happen to share hash e0cc5a3a704d2b9c6ff2a270c00e6b0742a6ebe0d16afb27885944e0a4c712e4;
they were independently checked against their respective A records. Full-3D
isotropic K=120 N/m, D=15 Ns/m, offset=.01 m and .25/.8/.25 s ramp/hold/release
are identical within each pair. The world offset direction is fixed; the actual
bilateral spring force can rotate or reverse as the robot moves. This is new C
3D evidence, not A's projected planar evidence.
In particular, `S3_normal` means **normal ANCHOR OFFSET**, not a guaranteed
fixed world-normal realized force.

Both arms explicitly select A's contact fixes/native upper advisory, retain the
affine 15 N rows, disable supplemental TCP speed and positive Track force-floor
gates, use gravity-settled accounting, and book cT=cR=0. ON uses default C
w=1000, gain=.01, .1–1 N activation and .04 m/s target cap. No weight sweep,
priority/budget relaxation or paid-Recover redesign was used.

All quantities in the table come from actual executed native rows. Positive
fraction and travel use current actual force direction with norm>.1 N during
the 1.3 s prescribed interaction. The same enabled-field formula is evaluated
from OFF's own current force for its diagnostic target. It does not change OFF
commands. RMS error is the full three-component point-velocity/target error.

| Run | Actual duration s | Positive fraction | Signed travel mm | Target RMS mm/s | Peak actual Fn N | Fn>15 ms | Final mode |
|---|---:|---:|---:|---:|---:|---:|---|
| S4 OFF | 2.002 | 0.0% | -3.547 | 17.138 | 9.988 | 0 | Track |
| S4 ON | 2.041 | 95.0% | +0.742 | 9.683 | 14.486 | 0 | Recover |
| S3 OFF | 2.002 | 0.0% | -3.558 | 16.805 | 9.988 | 0 | Track |
| S3 ON | 2.071 | 94.0% | +1.834 | 8.681 | 61.119 | 16.5 | Recover |

Fractions above a nontrivial +.1 mm/s are 0%, 94.96%, 0%, 92.77%, respectively.
Thus the differences exceed numerical roundoff. Signed travel is an integral
along the *changing measured force direction*, not displacement along the
declared input offset. At release, ON-minus-OFF point displacement vectors are
S4 (-6.617,-.233,+3.595) mm and S3 (-4.383,-1.346,+3.406) mm, norms 7.534 and
5.712 mm. These include task-path divergence. S3 ON's own net z displacement
during interaction is only +.320 mm, versus -3.086 mm OFF.

S4 ON's active-force travel decomposes into Track -0.127 mm, Brake +.455 mm,
Yield +.415 mm; it is not sustained Track yielding. All S3 ON interaction
travel +1.834 mm occurs during Track. Maximum TCP ON/OFF deviation over the
common first 2 s is 14.546 mm (S4) and 19.919 mm (S3); maximum reference-phase
differences are .122941 and .110375 rad. Both OFF arms continue Track/reference
motion after release; neither ON arm demonstrates restored Track in the post
window. Actual post-release coverage is .400/.439/.400/.469 s. Finite committed
blocks extend the nominal 2 s limit by .002/.041/.002/.071 s, respectively.

Release rebound against the declared world offset direction is .336/0/2.010/
7.313 mm, respectively. Task contact is already weak in these new 3D fixtures:
Fn<5 N occupies 69.9/89.0/72.7/89.9% of interaction. Remaining in supervisory
Track is therefore not proof of good task-force tracking.

## Rejections, accounting and cost of the response

S4 ON first rejects a proposal at actual source 61.319 s. Its uncommitted new
prefix's backup violates joint5 positive speed at forecast 61.3325 s, residual
.03524816 rad/s; all attempted backup durations reject. The previously valid
stored fallback is executed. Actual modes: Track until 61.319, Brake until
61.560, Yield until 62.820, then Recover through the observation end.

S3 ON first rejects a proposal at actual source 62.529 s. A prospective QP at
62.530 s has empty original affine hard rows/actuator intersection after force
release; its human model branch is inactive. That prospective branch is not
executed. The actual stored Brake command is a different continuation. Actual
Fn peaks at 61.118726 N at 62.530750 s, in Brake; all 16.5 ms of overage is in
Brake, zero in Track/Yield/Recover. Actual Yield begins 62.770 and Recover
62.850 s. The affine 15 N candidate rows remain present, while A's native upper
verdict is advisory in the backup/actual route. `prefix_verified` must never be
reported as an actual 15 N hard-force guarantee. Both OFF arms have no rejected
proposal in this observation.

| Run | Minimum available E J | Minimum H mJ | Signed outgoing human work mJ | Positive outgoing work mJ | Paid transfer mJ |
|---|---:|---:|---:|---:|---:|
| S4 OFF | 1.695706 | 3.642575 | +4.357425 | 4.357425 | .300000 |
| S4 ON | 1.697371 | 7.962500 | -.879573 | .041462 | 0 |
| S3 OFF | 1.695688 | 3.613925 | +4.386075 | 4.386075 | .300000 |
| S3 ON | 1.486166 | 7.931799 | -2.038358 | .113925 | .068201 |

Incoming signed human work can refill/spill H without being a task dissipation
credit. All cT/cR are exactly zero; paid transfers debit E and credit H as before.
All bank floors hold. Maximum native ledger closure is 2.265e-14 J. Independent
raw-row human/actuator power, signed-gravity settlement and paid/spill closure
checks pass. All actually solved Level1 optima are zero in these four runs;
unchanged slack budgets remain in effect. Slew bounds bind in 11/90/9/264 fast
intervals. Peak actuator amplitude fractions are below .188; affine hard-row,
soft-row, slack and slew details are retained in METRICS.json.

## Three original-feasible-set diagnostics

Augmented snapshots captured before successful actual commits are restored.
Observed commands are causally replayed to the selected states, including FT/
controller history, known input and previous torque. Every intervening native
q, velocity, actual force, torque and E/H balance matches actual logs exactly;
the selected native successor also matches actual rows exactly. No actual study
state was reset. Private accounting counters start at the saved current settled
balances; cumulative history origin is separate from current QP coordinates.

Each LP retains all original affine hard/actuator rows and the actual Level1
optimum 0 plus its unchanged 1e-8 slack budget. Only the diagnostic linear
force-direction objective changes. The full-vector target equality is also
checked without dropping any row. No diagnostic witness is dispatched.

| Actual state | Affine force-direction range mm/s | Chosen affine mm/s | Target mm/s |
|---|---:|---:|---:|
| S4 61.318 s | [2.177, 2.397] | 2.333 | 5.514 |
| S3 61.828 s | [1.623, 1.867] | 1.745 | 10.259 |
| S3 62.420 s | [-5.807, -5.626] | -5.747 | ~0 |

All full-vector targets are infeasible in these original one-step affine sets.
The LP extrema bind actuator/slew boxes; their nonzero dual constraints do not
include the shaping budget or other affine hard rows at these samples. The
range therefore identifies an immediate actuator/inertia/horizon restriction,
not evidence that Level1 priority should be relaxed. It does not prove a target
is unreachable over multiple steps or under unknown inputs.

There is also a remaining vector/tracking-cost tradeoff inside these narrow
ranges. At S4, maximizing directional velocity slightly improves field residual
but increases base tracking cost from 4.05e-5 to 7.29e-4. At S3 midpoint, the
maximum-direction witness increases the full 3D velocity error and original
objective (.044507 vs chosen .043628). Raising the direction alone is not the
same as minimizing the full-vector cost. Increasing weight cannot make the
one-step target feasible or certify a new backup. Later successor rejection is
separate from the chosen, actually accepted commands at these sampled states.

These are local affine diagnostics only; LP witnesses have no nonlinear/native
or backup guarantee. Full inputs, original QP matrices, witnesses, dual-active
constraints and exact native readbacks are in diagnostics/.

## Timing and readback artifacts

Actual active-field candidate times, median/p95: S4 19.272/37.335 ms (n=81),
S3 16.570/25.288 ms (n=1185). Their solver-only median/p95 values are
3.185/6.532 ms and 2.041/3.617 ms. These are actual command-associated offline
samples; rejected future proposals are separate. No runtime overhead or tail
reliability is inferred from differing/contended whole-run wall times.

`METRICS.json` contains all windows, three world velocity/force/target components,
phase/TCP/rebound metrics, modes, slacks, activity, energy and timing summaries;
actual per-candidate/solver samples remain in each run's ticks.json.
`TABLE.csv` is the compact measured table. `derived/*.npz` contains full actual
sample traces and diagnostic targets for both arms. `plots/S4_oblique.{png,pdf}`
and `plots/S3_normal.{png,pdf}` plot actual force, point velocity/target, travel,
banks and modes; table-force pulses and release rebound are visible.
`READBACK.json` verifies raw FK/material-point velocity, power/energy identities,
exact saved objectives, paired initial history and plot/table data. Diagnostic
READBACK.json independently checks stored witnesses in original row units.

The surrounding simulator/predictor/HOCBF still uses its spring/contact model;
the field consumes only the current synthetic force observation and point
contract. These four deterministic same-model observations establish a limited
motion response and its costs, not FT-only identifiability, general compliance,
hardware safety, probability or real-time capability. No further study or
formulation change is started at this checkpoint.
