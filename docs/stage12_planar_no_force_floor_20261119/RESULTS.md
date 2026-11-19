# Stage12 — planar link4 push, Track force lower bound OFF

**Implemented and actually ran six short closed-loop trials. No genuine H raw
guard occurred.** Removing6N works, but it does not remove the nominal force
controller's distinct contact-quality domain. Most no-floor trials reach that
domain first; a changed phase instead reaches the unchanged15N candidate
upper-force gate. These are observed finite cases, not impossibility proof.

仅仿真。本轮未重跑93s任务；Stage11/旧默认/旧输出保留。控制代码已本地提交
`1ab8a18f19a62b98a9e17533c2fecc6a09294eaf`，基线为`b0aeed6`。

## Exact changes and starting state

- `Track_force_low_N=None` omits both `force_lower_N` and
  `force_endpoint_lower_N` in affine QP and original native hard-prefix checks.
  All retained rows/coefficients/tolerances match; the legacy Track default6N,
  upper15N, torque/slew, workspace/joints/speed, both zero floors and all
  capture/Brake/Yield/Recover laws remain. Cache/config/prefix identities bind
  the changed limit. Brake/Yield/Recover keep their existing0N lower setting.
- Actual force is **F=a*Pi*[k(xh−xc)+d(vh−vc)]**, `Pi=I−n*nT`, implemented
  with PSD tensor matrices `K=kPi,D=dPi`, including Kdot/Ddot on ramps. The
  actual fixed tabletop geom gives n=(0,0,1). Actor, prediction, H derivative,
  original verifier, backup and immutable input hashes use the same law.
  It is a known virtual bilateral hand, not a native human collision model.
- Same exposed link4 material point as Stage11:
  local(.003566333370191,.036660331846799,.112158333172865)m.
  Exact200mm circle, constant10N Track target and gravity-settled
  `BE+=BE−Wa+deltaUg−paid−spill` remain. Verified dissipation credit is0.
- Main source60.879s is causally reconstructed from Stage11:150,796 native
  steps,27.20s wall; q/v/applied torque, settled banks and every deltaUg match
  bitwise, nominal-request error0. Actual admission is E1.729418319J/H8mJ,
  caps8J/8mJ, fresh supervisor/certificate/dwell. New input starts61.181s after
  actual.301s quiet gate plus verified queued installation. No in-run reset.
- One explicitly different phase uses actual Stage11 source50.000s,
  E2.089602819J/H8mJ (not an increased budget setting),107,280 native replay
  steps/19.82s wall, all exact. Its onset50.302s differs by10.879s/130.548°
  from the main onset. A saved-pose mass/Jacobian screen guided that choice;
  the actual native run, not the screen, supplies its outcome.

## Six actually applied outcomes

All force peaks below are **measured**, not k*offset. Every case has native
max|F dot table normal|=**0N**. Pulse profiles are scheduled windows, including
zero-force endpoints; they do not count as disengagement merely because pH=0.

| Case | Track floor | k/d; ramp-hold-release [s] | Actual duration [s] | Force peak [N] | Native min H [mJ] | Closest same-tick Track BH−rawH [mJ] | Actual first stop |
|---|---|---|---:|---:|---:|---:|---|
| Prior direction, matched baseline |6N|120/15;.25-.8-.25|2.000|1.767904|3.494536|+2.361065|61.779, solved future lower-force rejection|
| Prior projected direction |OFF|same|7.728|1.383980|7.372137|+6.211110|61.319, nominal contact-quality domain|
| More inward horizontal oblique |OFF|same|7.623|1.453849|6.801136|+5.654389|61.389, future nominal domain|
| Actual planar-velocity opposition |OFF|180/22.5;.25-1.2-.25|4.011|1.923343|7.549622|+6.380786|61.289, future nominal domain|
| Different phase, inward compressing push |OFF|120/15;.25-1.2-.25|7.982|1.401778|7.104990|+5.973018|50.450, solved future15N upper rejection|
| Slower opposition ramp |OFF|120/15;.75-1.5-.75|3.261 FAILED|1.655302*|6.291955|+5.129033|61.559, future nominal domain; later certificate expires|

*Last force peak covers the executed prefix, not the full planned3s pulse.
The first five stop at declared finite observation endpoints with valid applied
prefixes; baseline endsYield and180-case endsRecover, so neither is claimed
fully rejoined. PriorOFF, inwardOFF and phase50 do rejoin actual Track. The
gentle case is a failed overall fixture despite a valid physical prefix.

### What removing6N actually changes

Matched floor6/OFF initial NPZ arrays, model and input-program bytes are
identical; actual force trajectories later differ because robot motion differs.
First applied torque divergence is61.296s; q/v/F/pH diverge61.29625s.
Floor6 keeps Track Fn≥6.019955N and supports537ms actual QP/progress before
future61.788s force_endpoint_lower_N:3 fails by.000233642N. OFF genuinely
accepts21ms below6N (61.298–61.319), reaching4.104628N while still in contact.

The next restriction is **not another6N row**: the existing controller enters
SEARCH after10 updates of a corrected-force deficit exceeding half the10N
target; circular reference requires SLIDE. Corrected FT includes its existing
time alignment/tool inertia/gravity compensation; exact corrected FT is not
archived, so native Fn is not relabeled as that signal. A planned reference
can leave this domain before the actual contact separates. A generic runner
`qp_solved_rejected` fallback label therefore does not prove a solver was
called: these nominal-reference errors have no optimizer evidence.

### Primary original-phase inward trial / 主视频

Direction is world(−.707107,+.707107,0), K120/D15, full pulse61.181–62.481s.
Actual force peak/RMS1.453849/1.02398N; force is inward on the audited surface.
Track Fn spans4.925238–9.987613N; all-trial Fn spans0–10.023087N. With contact
defined **native Fn>0.001N**, all2,040 pre-stop Track samples(.510s), including
all832 active Track samples(.208s), have positive contact. Actual contact only
vanishes after Brake (first≤.001N at61.438s), not during the preceding Track.

Actual post-limit QP>0.01Nm plus true TCP progress lasts141ms, peak.381310Nm;
qualifying tangent speed20.9606–22.0648mm/s. Pre-stop Track progress is positive
at every native node and totals10.7408mm (includes.302s nominal pre-input).
At closest actual Track approach61.388s:
BH7.024726mJ−rawH1.370337mJ=**+5.654389mJ**; R_H=.220337mJ,
eta_H=1.150000mJ, shapedQP_H=1.151970mJ. No crossing or H guard is asserted.

Its actual fallback61.389s precedes FUTURE nominal-reference failure61.397s.
Fixed Yield/verified Recover return to Track. Gross outgoing work1.198864mJ,
net signed WH=−2.916167mJ; H later reaches cap through actual human input,
not an E payment. E-to-H payment0, H spill2.916167mJ. New E residual debit
.150082950J, E min1.579335J; independent ledger closure1.42e−14J. Sampled
positive outgoing Yield power/work are0. Point motion can have a vertical
component although the applied force is exactly planar.
Primary actual joint speed peaks.116134rad/s, torque utilization16.2793%,
slew300Nm/s at its unchanged bound, tool speed30.7519mm/s<200mm/s;
workspace/whole-tool edge margins are13.7823/123.5745mm. Worst observed
ledger closure over all six executed prefixes is3.69e−14J.

### Distinct upper-force and finite-coverage boundaries

Phase50 direction(+.707107,+.707107,0) is inward and couples toward compression.
Actual Track Fn reaches14.424604N; actual global peak14.44978N stays below15.
Future50.456s candidate instead predicts15.049172871N; original verifier rejects
it at actual50.450s, dispatching a valid stored Brake. No applied15N violation,
hard-row relaxation, solver infeasibility or H guard is implied.

Gentler ramp permits1.708045mJ maximum H spend but still encounters the nominal
contact-quality domain. Strict Yield begins61.640s. Its2.5s certified suffix
ends64.140s, while the input window ends64.181s (41ms still active, before
quiet dwell). At64.140 no next dispatch is covered; the fixture halts with
`forecast route state/time mismatch`, both floors positive. Last valid
dispatch64.139s is covered through64.140s. No fabricated continuation is
executed. This is finite coverage exhaustion, **not physical impossibility**;
no longer-horizon reserve, threshold or policy was substituted to obtain a hit.

## Verification and local artifacts

**130 targeted/default-regression checks passed in31.22s**, covering removed
affine/native rows, exact retained rows, upper15N, default6N, cache identity,
projection on flat/tilted tables, tensor derivatives/power, activity and prior
ledger/queue/certificate behavior. Saved native audits and10 Stage12 checks
pass for each executed prefix; they do not turn the halted fixture into a
completed experiment. Later render-only filename/preflight QA is separate.

`ARTIFACTS.json` gives exact Mac paths/sizes/SHA256, primary short native MP4,
raw-H/contact/power plot, matched floor comparison and phase50 diagnostic.
`METRICS.json` is compact numeric evidence; result-root `case_table.json` holds
full six-case aligned values, contact counts, caps/spills/closures and causes.
Each run has `*_invocation.json` and frozen source copies. All operative core
files match code checkpoint1ab8a18, verified in runtime_source_parity.json;
the frozen invocation's pre-edit HEADb0 alone is not implementation provenance.
Exact commands are in REPRODUCE.md. Old Stage11 files are untouched.

The removed6N limit is not sufficient to produce the requested≈6.8mJ net spend
or an H raw crossing in this tested set. Earlier nominal-domain/upper-force
protection and later signed incoming work explain these results. No arbitrary
user, continuous intersample, estimator-uncertainty, real-time, indefinite
Yield or hardware guarantee follows. No push/hardware/external send.
