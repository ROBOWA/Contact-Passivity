# Stage11 — gravity-settled E and proximal-link interaction

**Completed one uninterrupted92.993s native simulation, with the new account
actually governing QP/prefix/backup/guards.** The clearer medium interaction
meets the334ms applied-QP/sliding target. The later E guard genuinely dispatches
Brake directly from Track and permanently latches the same fixed Yield law.
The third interaction **does not reach an H guard**: a solved future candidate
first fails the original-model6N Track-force floor, so its valid stored backup
is dispatched. That unmet ideal branch is retained, not renamed or hidden.

这是仿真权限账户的保守重力势能结算，不是电机电池回生效率的测量，也不是新的硬件或连续时间安全证明。
Stage10 commit310499699353c3b472eaa74711215950fd40965c, defaults, reports and
videos remain intact. This is a separately selectable Stage11 scenario.

## Actual accounting and nominal physical parity

Each native0.25ms step uses actual applied actuator work and actual beginning/
ending-pose model potential, once, before upper spill:

```text
BE+ = BE- - Wa + [Ug(q_end)-Ug(q_start)] + verified_credit - paid_Delta - spillE
BH+ = BH- - dt*pH + paid_Delta - spillH; pH = -fH dot JH*qdot
```

The initial available E remains3J, upper available cap8J; H starts/caps/refills
to8mJ. Verified task/robot dissipation credits remain exactly zero. No lower
clip/reset, force/torque change or one-sided gravity credit is introduced.
`K+Ug+Eold = K+Enew+Ug(q0)` before independent cap histories; see ACCOUNTING.md
for signed derivation and the extra spill-history term for capped accounts.
The human bank is independent and is not added to that physical storage.

| First30s, actual23.180–53.180s /120,000 native steps | Result |
|---|---:|
| Actual new E start / peak / end |3 /3 /1.98194423062J|
| Old-account diagnostic shadow on SAME trace |3 /8 /1.21382865443J|
| Actual new / old-shadow upper spill |0 /.768200914975J|
| Actual Wa / signed deltaUg / residual debit |1.01797043059 /−.0000853387893 /1.01805576938J|
| Actual physical potential peak-to-peak |6.400848558J|
| Physical Pa range |−.6233270…+.6826581W|
| Actually settled residual interval-rate range |.03373165….03423230W|
| H / human work / payments / verified credits |8mJ constant /0 /0 /0|
| Independent chronological E reconstruction error |≤1.64e−14J|

q, qdot, actual torque, Pa, human force and task force are **bitwise identical**
to accepted Stage10 over this nominal interval. This proves the nominal
physical parity on the executed new policy. The old shadow is diagnostic only;
it supplies no live guard/certificate. The endpoint/quadrature difference
`sum(dt*Gdotq)-sum(deltaUg)` is−41.8808microJ for first30s and−70.2764microJ
over the full run; it is reported, not cancelled/refunded as dissipation.

The commanded radius is exactly100mm (diameter200mm), period30s, reference
tangential speed20.943951mm/s, same center. First-lap actual task material-point
XY spans are200.075324×200.053811mm. Constant10N nominal Fn error has
RMS.00950106N, peakabs.01432677N (Fn9.985898–10.014327N).

## Real proximal port and visible applied QP

Frozen Stage10 medium input acts on link5 at local(0,.04,.12)m. Its immediate
parent is **link4**. Stage11 uses link4 local
`(.003566333370191,.036660331846799,.112158333172865)m`, an exposed compiled
orange-mesh triangle centroid, checked by an outward ray. It lies6.583mm inside
the conservative native collision-sphere envelope; those surfaces differ.
The actual material point remains at least493.13mm above the table in this run.
Full6D TCP Jacobian rank6/nullity1 gives about3.34× instantaneous `||JH*N||`
at the new point versus old point, **not** a finite-motion/control guarantee.

The selected medium hand uses K200N/m,D3Ns/m,20mm initial offset, a null-space
inward direction plus0.5 opposition component, and a following linear anchor.
Its spring/damper force direction evolves with the actual point/velocity.

| Actual full-run medium,57.181–57.981s | Result |
|---|---:|
| Force norm peak / RMS |3.714744 /2.694890N|
| Contiguous actual Track + post-limit correction>0.01Nm + progress |57.562–57.896s,334ms /1,336 native samples|
| Peak actual QP deviation |.159207580Nm|
| True TCP tangent speed in that window |21.009518–21.983997mm/s|
| H minimum / margin above RAW H guard in that window |6.946571 /≥5.651373mJ|
| Incoming-positive `fH dot vH` simultaneously with QP/progress |132.25ms /529 native samples|
| Native Fn error against10N over whole medium window |RMS.594212N; Fn9.012549–10.621714N|

The reference is constant, not the measured contact force. Finite force
feedback, realized actuator dynamics, the imposed point force and QP are
coupled. The medium's peak negative force error occurs before meaningful
applied QP begins; an unperformed ablation cannot assign the later error to
QP alone. Brake/Yield have no10N force-tracking objective.

The separate exact matched component/no-human pair has identical saved
physical/controller/banks, manager initialization and SAME link4 point.
It measures **5.379–8.388mm** point difference and4.736–7.261mm positive
push-direction projection during its334ms qualifying interval. Max joint
difference is3.295degrees. All qualifying forces are inward on the audited
surface. The full-run10.931mm since-onset movement is **unpaired** and includes
ordinary wiping; it is not substituted for that causal component difference.

Stage10's original medium was0.4s,7.773283N peak/5.745345N RMS, at link5,
K400/D5 and a different direction/profile; its paired displacement was.803mm.
New medium is0.8s and lower measured force. Therefore this is not a link-only
ablation. The held-setting/world-direction comparison at link5 actually yields
greater displacement and longer QP, while link4 preserves normal force and H
headroom better: same334ms Fn-error RMS.531 versus3.457N and H≥6.947 versus
3.139mJ. See PROXIMAL_COMPARISON.md for matched inputs, q/TCP and force data.

## Three gated inputs, payments, recovery and genuine termination

| Program alias | Actual interval / ramp-hold-release [s] | Measured force peak / RMS [N] | Signed outgoing human work [mJ] |
|---|---|---:|---:|
| weak |53.181–53.781 /.1-.4-.1|.047067 /.035094|+.207372|
| medium |57.181–57.981 /.2-.4-.2|3.714744 /2.694890|−10.699888|
| strong (third opposing/depleting input) |61.181–62.481 /.25-.8-.25|1.779145 /1.360291|−.437174|

The third pulse has4.432157mJ positive-part outgoing work before its later
incoming portion; its smaller force norm does not make it the weaker energy
challenge. The force is independently known/applied on the robot, not an
estimate. Exact evolving vectors, anchors, body/local point and coefficients
are in inputs.json/native NPZ. No extra Yield/test input window is added.

Every onset has actual H=8mJ, previous input off, contiguous0.300s dwell,
captured Track and verified pending+future joint continuation. There are53
atomic E-to-H payments at≤3mJ/s, all in contact-free Track:

- Weak:7 payments54.081–54.141s, .207372028mJ; actual fullH54.141s.
- Medium:46 payments58.281–58.731s,1.359190637mJ; actual fullH58.731s.
- Third:zero payment. Actual human input refills H to cap, so recovery starts
  already full. Calling this an E-paid H recovery would be incorrect.

At61.760s the future candidate61.768s is solved (level1 optimum0) but rejected
by original-model `force_endpoint_lower_N:3`: predicted actual force is about
0.00008955N below the6N floor, versus unchanged1e−7N tolerance. It is **not
applied**. The valid stored Brake dispatches immediately, strict ordinary
fixed-piY begins62.081s, verified Recover starts62.861s, and C2 captured Track
resumes66.461s. There is no H guard. Ordinary Yield lasts.780s, actual point
motion2.008527mm including coast, net outgoing work−2.105843mJ and sampled
positive power/work0. No matched no-hand Yield causal claim is made.

After47.091s further applied Track, the genuine E guard at113.552s directly
dispatches Brake from Track, before any late solver-failure fallback:

```text
BE =15.005631867mJ <= thetaE_sw=15.007949561mJ
RE_B=0.007949561mJ, etaE=15mJ; current margin=-2.317694microJ
prior-tick margin=+1.296565microJ; H=8mJ > thetaH_sw=1.15mJ
```

Packet9036 is sampled/sent113.540s, delivered113.542s, age12ms at dispatch.
Settled balance precedes E-priority guard, QP is suspended on the guard tick,
and the verified suffix executes. TerminalYield starts113.673s using the exact
same fixed-compliant-yield-v1 as ordinary Yield, with permanent latch and no
payment/rejoin/restart through116.173s. Its2.5s observation has no human input,
sampled positive pH/work0 and.069472mm residual point motion. **This quiet
terminal segment is not a new active proximal backdrivability experiment.**

The finite Stage11 protocol is completed; inherited strict Stage9
`complete_continuous_pass` stays false because the requested strong-H-guard
branch did not occur. Both the raw historical check and the exact rejection
evidence remain available. No limit or balance was changed to disguise it.

## Full native limits, accounts and validation

| Full-run measured quantity | Result |
|---|---:|
| Native steps / fast ticks |371,972 at.25ms /92,993 at1ms|
| Available E minimum / final |15.000726 /16.529488mJ|
| H minimum / final |3.567843 /8.000000mJ|
| Actual Wa / signed deltaUg / residual controller debit |2.102636014 /−.879267936 /2.981903949J|
| Paid E→H / E spill / H spill |1.566563mJ /0 /12.496253mJ|
| Verified task/robot dissipation credit |0J|
| Logged closure / native independent reconstruction error |≤9.46e−14 /9.42e−14J|
| Max actual Fn /15N margin |11.747853 /3.252147N|
| Minimum actual Track force-floor margin |+.020890N|
| Whole-tool edge / workspace minimum margin |40.842672 /13.772034mm|
| Joint position minimum margin / speed peak |.071680rad /.290178rad/s|
| Actual torque maximum utilization / slew peak |17.1688% /300Nm/s|
| True tool-speed peak / cap |55.455871 /200mm/s|
| Unexpected native contacts |0|
| All Yield sampled max positive pH / positive work |0W /0J|

Slew is at its unchanged bound in Brake; the independent floating readout
margin−1.76e−12Nm/s is within the original named numerical tolerance, not a
relaxed constraint. Global Track XY spans200.097×202.153mm include disturbances
and rejoin; they are not a different commanded circle diameter. In-Track third
force-error RMS is3.510265N. Brake/Yield do not track the10N force objective;
Recover uses the verified approach/ramp and measured capture before rejoin.

Independent saved-data audit:29/29 checks; protocol audit:5/5 groups. Source
and supervisor readback adds18/18 observed-sequence checks; its independently
ordered cumulative arithmetic gives≤1.34e−13J closure. These differences are
reported floating summation effects, not corrected recorded balances. Source
review found no operative stale whole-Pa new-mode guard/prefix/tail. The legacy
Stage4A fixture/direct-wrench adapter explicitly refuse the new mode rather
than silently misbudgeting. Full regressions857 passed in573.35s; final50
Stage11 focused checks passed in12.56s, including three additions made after
full-suite collection. Actual continuous runner wall time1957.923s for92.993s
simulation, approximately21.05× slower than simulated time; no real-time claim.

## Provenance, artifacts and limits

All paths are relative to
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/`.
The authoritative invocation and ALL executed Python-source hashes/copies are
`results/stage11_gravity_proximal_20261119/continuous_gravity_link4_invocation.json`
and adjacent `continuous_gravity_link4_sources/`; actual controller checkpoint
is da70cb15d2445e77ee5ff0261592dc7e36172cef. Inherited raw Stage9
`source_base_commit=302770c` is historical runner metadata, not the Stage11
implementation SHA. The final manifest records final source and actual frozen
runtime provenance separately.

The final artifact manifest gives full/slow MP4, diagnostic/gravity/paired
figures, absolute paths, sizes and SHA256. Canonical data are
`continuous_gravity_link4/{physical_log.npz,ticks.json,events.json,inputs.json,
transfers.json,initial.npz,native_model.mjb,summary.json}`. See REPRODUCE.md,
ACCOUNTING.md, ROUTE_REVIEW.md and SUPERVISOR_READBACK.md for commands and scope.

Claims are confined to this finite deterministic known-input native grid,
known model gravity and original-model step/successor verification. Native
contact dissipation is not certified; conservative gravity is not measured
electrical regeneration. Unknown-gravity/force-estimator robustness,
continuous intersample bounds, uniform async margins, arbitrary-user safety,
indefinite Yield, hardware and real-time operation remain unproved. No push,
hardware run, external transfer/publication or persistent service change.
