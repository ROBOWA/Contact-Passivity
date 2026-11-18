# Stage 5 equation and scope audit

Audited baseline: `e2cce534871ed9eff351373757255886e32cd224`.
This is a code/evidence map, not a new controller or proof. The exact nine-page
18 November PDF is unavailable on this Mac. The normative formulas below are
the ones supplied in the session. Where the prompt supplied an equation range
rather than individual numbering, this map preserves that range instead of
inventing PDF labels or quotations. Exact PDF wording/number ordering remains
a source-verification gap.

| Normative requirement | Accepted implementation/evidence | Proven scope and remaining gap |
|---|---|---|
| Eqs. (1)–(8): `M vdot+C v+g=tau_a+JT^T fT+JH^T fH-tauR`; actual actuator power `Pa=tau_a^T v`; outgoing `pH=-fH^T JH v`. | `dual_ledger.py: DualLedgerObserver`; `oracle_physics.py: HumanPort`; actual `qfrc_actuator`, not desired control or constraint force. `demo_runtime.py` retains original actuator processing. | Seven direct motors, unity transmission, known link5 material point distinct from the task TCP. All A6 recorded port identities are consistent; 34 independent read-only FK/Jacobian samples match exactly. This is simulation instrumentation, not a wrench estimator. |
| Eqs. (1)–(8): passive task relation `fT.vT=-STdot-DT`, storage `S=.5v^TMv+Ug+ST`, `Sdot=Pa-pH-DT-DR`. | Robot storage and native physical work are recorded in `dual_ledger.py`; `TaskMeter` records task-contact work. `DT_lower=cT=cR=0` in accepted runs. | Native MuJoCo contact storage/dissipation has **not** been separately certified. Zero credit is the justified lower bound used. No contact/model residual, elastic energy or predicted work is charged to BH or refunded. Robot balance residuals are not a contact-passivity certificate. |
| Eqs. (1)–(8): `bE=Ec-Emin`, `bH=BH`; `bEdot=cT+cR-Pa-oE`, `BHdot=-pH-oH`; `0<=ci<=Di`, optional upper overflow. | `DualLedger.settle`, `paid_refill`, `closure`; native-step settlement and explicit `spill_E_J/spill_H_J`. | No bottom clipping/reset. Recorded and independently recomputed ledger equations close numerically. Human input can recharge BH. Actual negative actuator work can recharge Ec until its cap; that is not a predicted or elastic refund. Ledger correctness does not itself prove full continuous passivity. |
| Eqs. (10)–(14), Secs. 4.1–4.3: torque correction, actual magnitude/slew limits, hard physical/account prefixes. | `dual_fast_step.py: FastReplay.linearize/hard_values`; `dual_candidate_qp.py: solve_candidate`; `demo_qp.py` optional bounded retry. | Hard rows receive no slack. Predictor uses sampled state and candidate torque with separate 0.021 vs 0.020 contact calibration, not future realized plant force. Affine feasibility is local and not nonlinear feasibility. |
| Eqs. (10)–(14): local smooth-branch human HOCBF and controller shaping row. | `spring_hand.py: point_acceleration_affine/power_rate_and_torque_gradient`; `FastReplay.local_power_rows`: `dpH+(l1+l2)pH <= l1*l2*(BH-thetaH)+sigmaH`, `Pa <= lE*(bE-thetaE)+sigmaE` with zero state-fixed credits. | Includes explicit window derivatives during ramp/release. Native contact reaction derivatives differ from the frozen local analytic model; original-model replay, not an unproven analytic identity, supplies applied-prefix admission. No estimator/probability/uncertainty proof is claimed. |
| Eqs. (10)–(14): lexicographic minimum normalized nonnegative slack, then `Jk=.5dtau'Wtau dtau+.5(JTlin Lk dtau)'Wv(JTlin Lk dtau)+.5womega||JTang Lk dtau||^2`. | `tracking_hessian` and the two solve levels in `dual_candidate_qp.py`. Original-unit postchecks enforce row, torque and lexicographic tolerances. | Slack is shaping slack, not hard infeasibility. OSQP maximum iterations is nonconvergence, not physical impossibility. The optional second cap changes iterations only; all rows, objective and tolerances remain unchanged. |
| Sec. 5: original nonlinear fast-step gate and successor continuation. | `FastReplay(sim_truth=True)`, `recovery_certificate.py`, `demo_runtime.py`. Frozen model/known-input/reference/queue identities and exact native prefix checks precede commit. | Solved candidates can be rejected. The truth verifier is an independent copy of the original simulation model, distinct from the deliberately mismatched predictor. Finite substeps do not establish continuous invariance. Exact known-input prefix coverage does not cover arbitrary recontact. |
| Secs. 5–6: common Brake suffix, paired max-prefix reserves including zero, delay, actual processing, caps and terminal segment. | `common_brake.py: CommonBrakeRollout`; `paired_prefix_reserves`; `ExactRecoveryCertificate.remaining_reserves`; timestamped `ReserveMessage`. | Both reserves come from one physical replay. They are max signed prefix debits, not only terminal net work. Actual previous torque, pending commands and native integration state are carried. A fresh R alone does not prove a continuation. An invalid changed-state suffix is reverified/rejected. |
| Sec. 6: latest raw `theta_sw=R+eta` against same-time actual balances, E first; QP shaping clipped by `gamma*Tf`; simulated multirate latency. | `dual_supervisor.py`; `recovery_supervisor.py`; `demo_supervision.py`; `continuous_demo.py: aligned_short_count`. | Separate empirical joule margins, deterministic 2/3 ms reserve delivery and stale-order rejection. Short corrected queues end before an unseen 100 Hz update. A6 `etaE=15mJ`, `etaH=1.15mJ` were chosen from disclosed failed-domain evidence; no uniform asynchronous bound is proved. Simulated 1 kHz/100 Hz is not a realtime deadline. |
| Sec. 6: shared fixed compliant Yield, conditional physical entry and terminal latch. | `compliant_yield.py`; common replay checks actual slew/geometry/port power; supervisor latches permanently on E guard, including during Brake/Yield. | A6 ordinary/terminal same-entry trajectory differences are 1.216/1.194 mm over 2.5 s. This is vector difference from removal of secondary input, not an active-budget-benefit comparison. Ordinary actual excursion is not greater than the no-secondary scalar peak. Tested positive pH tolerance is named, positive work reported; no indefinite/arbitrary-human guarantee. |
| Sec. 7/session recovery contract: independent no-contact dwell; ordinary-Yield-only rate-limited conserved paid transfer; whole refill+Recover funding; recontact Brake; C2/force-qualified rejoin. | `paid_recovery.py`, `demo_recovery.py`, `recover_reference.py`, `RecoverySupervisor`. Contact uses structured window activity, not zero pH. Post-transfer continuation is verified before mutation. Known future contact must finish before dwell/recovery. | Fixed-Yield waiting is bound into a new immutable certificate; it is not mislabeled Recover. First-payment delay is explicit. Recontact requires a fresh input-compatible continuation. Measured 100 ms handoff tolerances gate Track. Physical refill/Recover trajectories remain finite deterministic tests, not recursive-feasibility proof. |

## Three different failure questions

* **BH=0 / first-prefix hard conflict:** the canonical zero-budget case exposes
  about 1.257 microjoules of first outgoing work with zero first-prefix torque
  sensitivity. Its sampled affine account row can be inconsistent regardless
  of soft shaping slack. It is an out-of-domain initial condition for that
  input/held state, not evidence every zero-budget case or every physical
  braking law is impossible.
* **Tight verifier injection:** the deliberate 9 N nonlinear acceptance ceiling
  rejects an otherwise solved candidate near the 10 N task. It is a disclosed
  test injection, distinct from original hard-row infeasibility and solver
  nonconvergence. No rejected candidate is silently applied.
  This candidate-only injection does not prove that the canonical fallback
  satisfies 9 N: that fallback is verified in its original configured domain.
* **A6 late level-2 failure:** the unchanged actual source was 63.210 s; the
  uncommitted candidate failed at prospective 63.212 s after both 30,000 and
  300,000 iterations. Original level 1 reported an optimum, so this was not a
  demonstrated hard conflict. Stored verified Brake began first. The genuine
  raw E guard at 63.221 s then permanently latched terminal **during Brake**;
  strict TerminalYield began at 63.291 s. It was not a fault-free E-triggered
  initial Brake transition. The canonical/reconstructed affine problem is
  analyzed separately when its exact matrices are available.

## New diagnostic boundary

`stage5_feasibility.py` expands original actuator/amplitude/slew and hard rows,
runs exact hard-feasibility LPs for all seven coarse group subsets, and runs a
dimensionless normalized Phase-I relaxation. It never changes a controller
decision, torque, reserve, balance, geometry limit or solver tolerance.
Original-unit residuals and scales are reported. The Phase-I witness can be
nonunique and its relaxed violations are not an irreducible conflict set.
Coarse minimal infeasible group sets locate conflicts in this **affine**
problem only. Removing groups changes the problem; a feasible subset is not
an admissible robot command.

Reproduce saved diagnostics with:
`python -m kuka_table_sim.stage5_feasibility SAVED_PROBLEM --out diagnostic.json`.
`save_problem` retains original arrays and optional complete soft/objective data
for the unchanged `solve_candidate` replay; no native simulation is invoked.

The exact PDF source check, global continuous invariance, recursive feasibility
for arbitrary users, a uniform uncertainty/asynchrony bound, realtime capability,
injury prevention and indefinite terminal certification remain unproved. No
KUKA MPC, Gaussian passivity or novelty claim follows from these tests.

## Saved three-category comparison

Full machine-readable comparison:
`results/stage5_boundaries_20261118/failure_categories.json`.

| Case | Original hard-row result | Subsequent result | Interpretation |
|---|---|---|---|
| A6 prospective 63.212 s | Feasible; normalized Phase-I objective 0; no coarse hard conflict. | Minimum normalized soft-slack cost is 0.2634094279034453; level 2 reaches both 30,000 and 300,000 iterations. | Required soft shaping slack plus solver nonconvergence, not hard infeasibility. The prospective prefix was not applied. |
| Canonical genuine BH0 | Infeasible; `account_prefix` **alone** is a minimal coarse conflict; actuator/slew alone is feasible. | First debit `1.2572652916805338e-6 J`, first human-row gradient exactly 0. | A sampled hard account boundary. Soft slack cannot repair it; this is not a universal physical impossibility. |
| Canonical strict 9 N verifier | Original hard rows feasible and original QP solved. | Original nonlinear gate accepts; deliberately tighter 9 N gate rejects. | A separate, explicitly injected acceptance condition, not an original-QP hard conflict. |

The named `0*delta<=-1` test has its own optional `artificial_injection`
group. It is never labeled a physical-geometry conflict. The seven normal
group subsets become fifteen only when that explicit fourth group is present.

The canonical unsolved BH0 branch retains a summary but no affine NPZ because
the accepted study writes arrays only for solved cases. The diagnostic therefore
regenerated its original finite-difference rows from the saved no-human sample
on isolated copies, without rerunning the 12 s warmup. Its names/tolerances,
first debit and zero first gradient match the canonical output exactly.

The late reconstruction replayed 204,840 **recorded** native commands and past
known-force samples, with every q/v state bitwise equal. It rebuilt causal FT
and nominal-controller history, including actual Recover initialization and
post-application integrator flags; no past QP or backup decisions were rerun.
Maximum saved-request difference was `5.083933274363517e-11 Nm`, below the
existing `1e-10 Nm` runtime tolerance. The short prospective proposal reproduced
the 63.212 s failure with exactly matching recorded theta and soft intercepts.
The original future A/H matrices were not archived, so no bitwise comparison
to those unsaved matrices is claimed. The reconstructed complete numerical
problems, and analytical replays at both caps, are preserved separately.

Reproduction details and the driver SHA256 are in
`results/stage5_boundaries_20261118/late_level2_reconstruction/README.md`.

## Stage 5 evidence boundaries

The new `stage5_wrench.py` input is a prescribed smooth force, not the
spring--damper hand. Its local row uses
`dpH=-fdot.vH-fH.aH` and torque sensitivity `-fH^T JH M^-1`.
For a body-frame direction, `fdot` includes the actual `omega cross fH` term.
The force is evaluated at the actual material-point pose, and independent
contact-window activity stays true at a zero-force onset. Its predictor still
has a separately declared calibration; the native original-model verifier
checks the actually applied torque and realized power. These direct-force
rows do not expand the proven domain of the spring--damper derivative.

The 62 rows in `results/stage5-direct-screen-grid-20261118/summary.json` are
unfiltered native response **screens**, not 62 applied-controller acceptances:
56 open prefixes complete, six stop at a first physical/account violation,
and 40 independently tested hypothetical common backups are feasible. The
backup is not applied to the open response. Two of the six actual open
violations are the explicitly large-force rows.

The new applied sets contain 24 independently initialized cases: 20 finite
passes and four halts before the first force step because the chosen common
continuation cannot establish the strict fixed-Yield power condition.
Those four inputs are outside this tested continuation's admission domain;
an external human force cannot physically be rejected. A finite pass can
include solver failure or a rejected successor followed by the valid stored
fallback. It is not a claim of fault-free nominal tracking. Original failed
rows are retained; supplemental directions/magnitudes are separate cases.

`stage5_recovery_boundary.py` branches from actual 27.85/28.15 s Yield and
30.0 s Recover snapshots with causal controller/actuator history and the
Stage 4B configuration. Its supervisor, continuation handles, reserve packet
and transport clocks are freshly initialized, rather than restored from the
source manager. These are independent component branches, not splices into
the accepted main history. The sufficient-funding case applies one conserved
paid transaction and a short physical prefix after admission of the complete
chosen refill/Recover route; it does not apply a second whole recovery.
The insufficient-funding branch declares a new initial bank one microjoule
below the chosen complete-plan bound and applies terminal fixed Yield. This
is chosen-plan funding failure, not physical impossibility.

The dwell case tests independent contact reset and denial of payment; it
stays in fixed Yield and does not exercise the supervisor's recontact-to-Brake
method. The separate connector case admits a freshly computed current-input
Brake route, including the already committed Recover prefix, then applies
Brake and fixed Yield. Its recontact handle refers to that newly checked
route, not the old conditional no-contact connector. The accepted canonical
main remains the evidence for the fully applied paid Recover and rejoin.

The canonical main comparison preserves all 50 recorded physical arrays
byte-for-byte. The exact published PDF remains unavailable for a wording
check, and these additional finite cases establish no uniform force, latency,
contact-location, direction or indefinite-Yield envelope.
