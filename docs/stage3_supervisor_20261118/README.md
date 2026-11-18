# Stage 3: finite offline dual-ledger supervisor fixtures

**Status: Stage 3 implemented and locally validated for the finite offline scope.**
The executed final batch is `results/stage3-supervisor-validated-20261118/`.
All seven in-domain fixtures complete; the zero-human-budget fixture is
explicitly rejected before application. The read-only evidence reviewer passes
all 19 checks in `evidence.json`. Final regression: **220 full / 72 focused tests**.
Accepted source baseline is `10ad57b2334b0bcfa1e5066a0814c69f3cb92321`, on
`research/kuka-dual-ledger-stage1-20261118` in the continuing isolated worktree.
Earlier pilot folders are retained, including the diagnosed smaller terminal
budget. Final evidence does not replace or conceal those results.

## Physical sample and declared fixtures

The driver reuses the Stage 2 KUKA circle, warms it without a human for 12 s,
and forks its actual on-circle q/qdot, controller phase, MuJoCo integration
state and previous **applied** actuator torque. This is a compact physical
sample, not a full periodic task repeated under the new supervisor. Each
independent fixture declares its initial ledger configuration at this sample;
there is no account, pose, velocity or time reset after its first physical
step. Fixture initial budgets differ from the warmup's settled budgets by
design and are saved in `initial.npz`/`summary.json`, rather than presented as
an in-run refill or energy transfer.

Human contact is known at `link5`, body-local `(0,0.04,0.12)` m. With entry point
`p`, point-velocity direction `e`, and scalar strength `a`, its model is
`fH = K(xh-xc) + D(vh-vc)`, K=`40a` N/m and D=`5a` Ns/m. The anchor starts
at `p-0.005e`, moves by a C2 quintic to `p-0.015e` over relative 0.4–0.8 s,
then holds. A smooth scripted window is already on its plateau at the sample;
release occurs over relative 1.6–1.8 s. **Active contact is initialized at the
snapshot: these fixtures do not observe its preceding smooth activation.**
Force is exactly zero after release. The long suffix includes the extra hand
motion, release and approximately 0.78 s of quiet settling.

The configured final cases are:

| Case | K / D | Initial Ec / BH | Intended short-fixture behavior |
|---|---:|---:|---|
| weak | 4 N/m / 0.5 Ns/m | 20 J / 0.05 J | Six near-nominal Track ticks |
| medium | 24 / 3 | 20 J / 350 µJ | Visible admitted QP correction; no Brake |
| strong | 40 / 5 | 20 J / 234.921577931 µJ | QP then raw human guard, Brake, movable Yield |
| terminal | 40 / 5 | 1.017256866108 J / 0.05 J | Initial raw E guard, permanent terminal latch |
| hard / timeout / reject | 40 / 5 | 20 J / 0.05 J | One Track tick, injected candidate fault, verified suffix |
| zero | 40 / 5 | 20 J / 0 J | Expected out-of-domain initial-continuation rejection |

Emin is 1 J, the controller upper cap is disabled for these independent
fixtures, and the human cap is 0.1 J. Strong BH is the original common-plan
RH plus 50 µJ empirical human margin and 5 µJ headroom. Terminal available
controller balance is the original RE plus **2 mJ**, below its raw **RE+3 mJ**
guard: its latch tests reserve protection before controller energy exhaustion.
This replaces the pilot's 0.5 mJ initial surplus/1 mJ guard margin after the
no-hand comparison exposed insufficient controller budget. It is an explicitly
declared independent-fixture initialization change, never an in-run reset.
Weak/medium are intentionally millisecond Track fixtures, not long engagement
or task-performance studies. The different force profiles and initial budgets
are declared independent cases, not matched causal ablations.

## What is integrated and checked

Virtual fast/slow rates are **1 kHz / 100 Hz**, with native **0.25 ms** MuJoCo
integration and same-substep physical work settlement. At bootstrap, a full
common continuation is verified before any committed step and an initial
paired reserve message is available immediately. Later paired reserve
messages are sampled every 10 ms from the current continuation and scheduled
with alternating **3/2 ms nonzero simulated delivery latency**. They retain
send order and sample/send/availability timestamps; stale or nonincreasing
messages are rejected. This is deterministic simulated multirate scheduling,
not a continuously threaded implementation or a wall-time deadline claim.

Physical signs remain `Pa=tau_a^T qdot`, `pH=-fH^T JH qdot`, outgoing positive.
Credits remain zero: `Ec_dot=-Pa-oE`, `BH_dot=-pH-oH`. Actual upper overflow
is included in prefix debits, and neither lower floor is clipped. Human input
can recharge BH; it does not refund Ec. The native task contact storage and
dissipation split remains uncertified.

Guards use latest received **unfiltered** `theta_sw=(RE+etaE,RH+etaH)` against
actual, same-time settled `(Ec-Emin,BH)`, with E priority. The driver sets
etaE=1 mJ (terminal replacement: **3 mJ**) and etaH=50 µJ; they are separate empirical joule margins without
a uniform error/asynchrony proof. Injected QP shaping thresholds start at
`(0.1 J,0.00015 J)` and move toward raw thresholds at at most
`(0.5,0.1) J/s * Tf`. Guards run before QP work and remain independent of that
rate limit. Neither physical floor has QP slack.

The candidate QP uses the existing two-level slack-then-tracking objective,
torque magnitude/slew limits, hard physical/account prefixes and local soft
power rows. If nominal satisfies every intercept/hard bound with zero slack,
zero correction is already optimal and avoids finite differences/solving.
Otherwise the regular finite-difference candidate problem is solved. A solved
QP is still only a proposal: an isolated original-model native replay checks
its physical/account prefixes, and a **new verified common Brake→Yield tail
from its successor** is required before dispatch. Committed physical-prefix
balances are compared with those independently verified balances. Rejection
never silently applies the candidate or substitutes unverified nominal torque.

The common continuation propagates the initial **1 ms held actual torque**,
then uses an 80 ms physically tracked inverse-dynamics C2 joint Brake with a
small force-aligned yielding-entry reference when contact is active. Actual
amplitude and slew processing and native actuator/integrator dynamics remain
in the replay. No imposed velocity or pose jump replaces that process. Both
reserves come from **the same trajectory**, including every delay, Brake and
attached 2.5 s Yield prefix: `Ri=max(0,max_s integral_0^s ri dt)`. Prefix
origins are recomputed as the suffix is consumed; terminal signed net debit
cannot replace the reserve because subsequent recharge can hide earlier work.

Dispatch reuses a suffix only when its current native state/balances/previous
torque exactly match the saved certified snapshot and the same model/hand law
remains in force. Otherwise the entire remaining suffix is freshly replayed
from current state, including fixed-Yield policy consistency. Changed
candidates receive a new successor tail. The cache is an exact deterministic
native-prefix reuse, not a covered-neighborhood or robust successor-set proof.
A replay containing a pending Brake→Yield transition rechecks the declared
joint-stop set at its first piY command; a changed state cannot bypass entry
membership merely by recomputing the correct piY torque. An all-Yield suffix
instead relies on its previously validated entry and checks ongoing piY,
power, physical and account coverage; compliant motion does not require a new
stop on every Yield tick.
A failed continuation reports the first physical/budget/contact failure and
halts; it is never relabeled a safe fallback. The certified remaining horizon
shrinks as the suffix is consumed and is not silently renewed.

Task phase stops advancing in Brake/Yield. Ordinary Yield and terminal-locked
Yield use the **same fixed functional torque law**:
`piY = qfrc_bias - (20/s) M(q) qdot`, processed through identical actuator
limits. The E guard latches terminal destination even if already yielding;
terminal resume and transfer/refill requests are denied permanently. The
first physical piY command is recorded separately from latch time. All human
power from that first command is tested, with max positive pH tolerance
**1e-7 W** and separately reported `integral max(pH,0)dt`. Same-entry no-hand
replay isolates hand-induced displacement from coasting against a declared
**1 mm** threshold. Gravity compensation plus damping is a tested policy,
not a general pH theorem.

## Executed final evidence

| Case | Applied Track ticks / peak correction | Observed outcome |
|---|---:|---|
| weak | 6 / 0 Nm | Track only, zero correction |
| medium | 6 / 0.148602 Nm | Track only; all six ticks intervene |
| strong | 2 / 0.159697 Nm | Human guard → Brake → Yield; min BH84.5990 µJ |
| terminal | 0 / 0 Nm | E latch at entry; min bE2.000000 mJ |
| hard / timeout / reject | 1 / 0 Nm each | Distinct injected faults dispatch current verified suffix |

Strong and terminal strict Yield each have sampled max positive pH **0 W**
and positive human work **0 J**; coast-subtracted peak deflections are
**4.85043 / 4.92167 mm**. The strong branch therefore separates compliant
response from coasting. Strong minimum **Ec=19.983769195 J, BH=84.599049 µJ**;
terminal minimum **Ec=1.002 J, BH=0.049820078422 J**. The final terminal
same-entry no-hand comparison also stays above its floor, **Ec_min=1.000387297 J**.
Both actual hand profiles are force-free after relative 1.8 s and include more
than 0.78 s of quiet settling. Peak human force is 0.636172 / 0.640950 N at this
single point/direction/profile; this does not certify every force within that
magnitude ball. Strict Yield starts at relative **0.083 / 0.081 s**, separately
from strong human guard at 0.002 s and terminal latch at 0 s.

The common long-plan probe gives **RE=0.015256866108 J** and
**RH=0.000179921578 J** for 1 ms delay +80 ms Brake +2.5 s Yield. Terminal
signed net debits are **−0.009490308190 / −0.001998853398 J**, so net recharge
does not remove the earlier paired reserve requirement. These particular
initial reserves belong to the original common probe; changed accepted Track
candidates have their own successor reserves recorded in `ticks.json`.

Every committed native prefix matches the independent original-model verifier
balances exactly in the saved float64 samples (maximum debit error **0 J**).
Maximum ledger closure error across the seven cases is **1.60e−13 J**.
Maximum approximate-predictor versus truth one-step prefix error is
**8.953e−7 J**. Applied magnitude/slew, geometry/contact, phase-freeze and
floor checks pass; maximum applied slew is 300 Nm/s (within 1e−7 Nm tolerance).

The whole final batch took **238.946 s** wall time. Weak/medium each cover
only 6 ms physical Track; the strong/terminal cases cover 2.583 / 2.581 s.
Measured active-QP median/max timings are FD **9.716/9.966 ms**, solve
**2.676/4.495 ms**, and original step verification **0.664/0.712 ms**.
These are offline host measurements (the regression batch ran concurrently),
not 1 kHz execution claims. Final full tests: 220 passed in 114.85 s; focused
tests: 72 passed in 27.02 s. Track-only path RMS is approximately 1.716 mm; measured
force RMS is 0.009126 N weak /0.003430 N medium over these short windows, not
replacement estimates for the accepted 30 s circular task.

Preserved pilot limitation: with only 0.5 mJ surplus, the terminal no-hand
comparison had Ec_min=0.998887297 J<Emin=1 J, despite the actual hand branch
passing. It is not accepted as an admissible alternative backup. Final
initialization raises the surplus to 2 mJ and etaE to 3 mJ, without an in-run
reset. This is an empirical finite-fixture choice, not a universal reserve
bound. The earlier pilot medium used K40/D5 and BH500 µJ; final medium uses
K24/D3 and BH350 µJ.

The final diagnostic follow-up explicitly names active soft rows and records
their signed margins, nominal torque and full correction vector. In
`results/stage3-active-row-audit-20261118/`, all six medium and the first two
strong Track steps activate `human_HOCBF` (row margins within 1.2e−16 W/s of
zero); `controller_rate` remains inactive. `active_row_audit.json` verifies
those applied torques and physical prefixes match the original full-batch
records exactly. These are logging audits, not new control comparisons.
The strong audit ends before its guard transition; the complete guard/Brake/
Yield evidence remains in the original final batch. Original raw logs were
preserved, and future runs record the additional fields directly.

Fault injections are explicitly test-only: `hard` adds an impossible zero
hard row `0 <= -1`; `timeout` injects a virtual deadline miss, without treating
measured wall time as a 1 ms cutoff; `reject` solves a candidate then applies a
test-only 9 N verifier force ceiling instead of the ordinary 15 N ceiling.
Soft slack is not hard infeasibility. The zero-BH probe rejects its initial
continuation at the first held-command native prefix: predicted BH is
**−1.257265 µJ at relative 0.25 ms**, and zero physical steps are committed.
It is an out-of-domain counterexample, not evidence a brake can always save
an already empty human account.

## Limits and reproduction

The QP contact predictor retains the independent normal solref mismatch
0.021 versus the plant/verifier's 0.020. The PDF analytic human-power derivative
is justified for the local explicitly modeled smooth branch. Native MuJoCo
contact derivatives differ; an affine HOCBF row does not prove the native
differential inequality. Applied step constraints rely on original-model
resolved-prefix replay, successor continuation admission and explicit Yield
power checks. Task-contact dissipation credit remains zero; no unverified
friction, model residual or elastic energy refunds Ec or alters BH.

Claims are discrete deterministic evidence on the declared finite hand/contact
envelope. There is no continuous invariance proof, uniform eta guarantee,
arbitrary-user/indefinite terminal protection, realtime claim, recovery,
recharge or integrated multi-push sweep in this increment. Solver, replay and
whole-case wall times are measured offline and saved independently of virtual
rates. Recovery/recharge/rejoin and the integrated multi-push study remain for
the next increment. Stage 3 is not a claim that the complete final filter is
finished.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.stage3_supervised_study --out results/supervisor-NEW --case all
# Use --case weak|medium|strong|terminal|hard|timeout|reject|zero for one fixture.
$PY -m kuka_table_sim.stage3_evidence --results results/supervisor-NEW --out results/supervisor-NEW/review.json
$PY -m kuka_table_sim.stage3_supervisor_plots --results results/supervisor-NEW --out results/supervisor-NEW/strong_terminal.png --qp-inset
$PY -m pytest -q
$PY -m pytest -q tests/test_common_brake.py tests/test_compliant_yield.py tests/test_dual_supervisor.py tests/test_stage3_supervised_study.py tests/test_dual_fast_step.py
```

The CLI refuses existing output directories. Each case stores its initial
snapshot/configuration, initial continuation, physical native log, timestamped
ticks and events, summary, and (where Yield occurs) same-entry no-hand trace.
The final root summary/evidence/validation/plots belong in
`results/stage3-supervisor-validated-20261118/`; pilot files remain preserved.
`study_validation.txt`, `full_validation.txt`, and `focused_validation.txt`
retain exact execution results. `evidence.json` includes raw-file SHA256/bytes;
`source_manifest.json` records the validated source hashes. The plot is
`results/stage3-supervisor-validated-20261118/strong_terminal.png`; all curves
are raw, with actual sample timestamps and explicit first-Brake/first-piY markers.
Related component details are in `docs/stage3_brake_20261118/README.md` and
`docs/stage3_yield_20261118/README.md`.
