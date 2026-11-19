# Stage 10 theory/source audit / 理论与实际实现边界

Baseline inspected: `3d38cc1a5dd6f0dda37670fae7e5d0dd59822d67`.
This is a finite native MuJoCo experiment, not a hardware certificate.

## Sources actually available

* **Read locally:** `/Users/carl/Downloads/Track_QP.pdf`, one page,
  111,964 bytes, SHA256
  `cbb5573378749b0dab08d456bd1437f442247d33fbe3e063c8c7de2e55080405`.
  Verified with `pdfinfo` and `pdftotext -layout`. The page states lexicographic
  `(sigma_H, J)`, hard E/H cumulative-work rows at all chosen prefix nodes,
  hard geometry/torque/realized-previous-torque slew, and soft second-order H
  shaping with nonnegative slack. Its H RHS is `lambda1*lambda2*BH`; this page
  does not include shifted reserve, E soft row, an estimator or a noise theorem.
* **Not found in the inspected local locations:**
  `FOH_Dual_Tank_Derivation_ZH.pdf`. The project tree plus bounded
  Downloads/Documents/Desktop filename searches were inspected. Its bytes,
  page wording, SHA and proofs have **not** been verified here. The user-provided
  description (estimator f/g/contact point and uncertainty work bounds) is
  treated as a requested comparison, not as a locally verified source.
* The nine-page Nov 18 formulation was previously supplied as an authoritative
  user transcription attributed to SHA256
  `51b86ef9c1f60791f37c16ced8fe6a8581b17c507663c89645e5e624e49473fd`.
  Stages 6/7 crosswalks already say no receipt of those PDF bytes is claimed.
  The current code implements that broader sampled two-soft-row instance and
  the user-approved fixed TerminalYield override. It is not literally identical
  to the simpler one-human-slack Track_QP page.

## Equation-to-code assessment

| Item | Actual source | Assessment / 实际范围 |
|---|---|---|
| `Pa=tau_a^T qdot`, `pH=-fH^T JH qdot` | `dual_ledger.py:138`, `oracle_physics.py:HumanPort`, `stage5_wrench.py:DirectFastReplay` | Actual native actuator torque including gravity/bias; body-fixed material-point Jacobian; independent generalized-force power cross-check. Positive pH means robot→human, while positive `fH dot vH` means human→robot. Known scripted input is not an estimated human wrench. |
| Available banks and settlement | `dual_ledger.py:50` | `bE=Ec-Emin`, `BH`; signed work, upper spill and equal-opposite paid refill. No bottom clip/reset. Both physical lower floors are zero. Credits in this study are **zero** because native contact dissipation/storage separation is not certified. A closure residual is bookkeeping evidence, not a full mechanical passivity theorem. |
| Track_QP hard prefix work, physical and actuator rows | `dual_fast_step.py:FastReplay.hard_values/linearize`, `dual_candidate_qp.py:82` | Linearized at native 0.25ms nodes inside a 1ms hold; true finite nonlinear replay independently checks every resolved node. No continuous intersample bound is implemented. |
| Track_QP J torque/task twist objective | `dual_candidate_qp.py:46` | Implements positive-definite torque weight plus predicted end-velocity/task linear/angular terms. End-velocity sensitivity comes from the independently biased predictor finite difference. |
| Lexicographic minimum slack then J | `dual_candidate_qp.py:82`, `lexicographic_recovery.py:15` | Positive normalized H/E slack cost first, then J within saved optimal sum-cost tolerance. Stage6 torque-only numerical recovery preserves the slack-sum feasible set rather than freezing individual LP slacks. Unlimited nonnegative shaping slack cannot by itself make the hard polyhedron empty. This two-row instance extends the Track_QP page's one H slack. |
| Active-branch H shaping; inactive slack zero | `dual_fast_step.py:local_power_rows`, `stage5_wrench.py:DirectFastReplay.local_power_rows`, `human_activity.py` | Sampled spring/hand branch uses modeled derivative; prescribed force uses `-fdot dot vH-f dot aH`. Definitely inactive current structured port disables/pins H slack. Zero power/force alone does not imply inactivity. Native contact derivative discrepancy remains disclosed. |
| Optional E-rate shaping, shifted sampled thresholds | `dual_fast_step.py:local_power_rows`, `dual_supervisor.py:373` | Implemented sampled shaping, zero fixed credits. Raw switching threshold is distinct from shaped QP coefficient. Non-QP→QP entry initializes current raw pair, normal ticks clip once by gamma*Ts, Recover→Track retains limiter. No continuous time-varying-theta HOCBF theorem is claimed. |
| Common paired reserve / queue / candidate gate | `common_brake.py:76`, `recovery_certificate.py:196/263`, `stage9_candidate.py:28` | Same actual bounded trajectory for both accounts, maximum debit includes zero prefix, pending commands, Brake and finite Yield. Actual post-limit QP torque is what is replayed. Changed model/input/state invalidates a certificate. Solved candidate may still be rejected; a rejected candidate is never silently applied. |
| Raw guard and independent margins | `dual_supervisor.py:382`, `demo_supervision.py` | Actual settled balances, newest available paired packet, E guard first then H, before QP. Implemented empirical eta in J, logged simulated delay. Uniform asynchronous/uncertainty sizing and real-time deadline proof are deferred. Reserve is the full dispatchable pending-prefix+Brake+Yield continuation; it must not be called an independently proved immediate-Brake-only scalar everywhere. |
| Yield and terminal override | `compliant_yield.py:27`, `recovery_supervisor.py`, `paid_recovery.py` | Ordinary/terminal use identical fixed `bias-20*M*v` torque path without QP; terminal latch forbids refill/restart. Pointwise pH and positive work are finite sampled conditions on tested force traces, not a universal arbitrary-user backdrive theorem. |
| FOH estimator f/g/contact point and joint uncertainty work bounds | No installed deployable estimator/bound interfaces found; baseline `ft_sensor.py` explicitly states ideal simulator COM acceleration | **Genuine missing robustness feature**, not supplied by a biased native contact predictor. Current known-force/Jacobian channels and native future-truth verifier are simulation oracles. No estimator uncertainty budget, robust FOH work bound, robust feasible stop envelope or uniform intersample guarantee is established. |
| Stage10 noise test | `stage10_sensing.py` | Causal private scalar normal FT measurement injection before nominal compute; truth plant, actual external force, power ledger and native verifier remain separate. A finite Gaussian test does not prove a sensing envelope. Controller still uses ideal COM acceleration, known human program and a truth-verifier oracle; deployment robustness is not asserted. |
| Stage10 model mismatch | `stage10_model_axes.py:frozen_contact_predictor` | Plant friction and native virtual normal stiffness are varied in separate one-factor cases before physical source entry. Predictor friction/ratio stay nominal and timeconst=.021s versus plant .020s. Native verifier sees actual modified plant; this is a simulation-gated test, not an unknown-plant guarantee. |

For the extra stiffness axis, native positive-format `solref` uses
`b=2/(d_width*timeconst)` and
`k=d(r)/(d_width²*timeconst²*dampratio²)`.
Thus `dampratio=1/sqrt(k_factor)` at fixed `.020s` varies the normal virtual
stiffness coefficient by ±20/40% at equal impedance/residual while keeping its
damping coefficient fixed. This is not a globally constant physical spring or
a contact-energy certificate; realized trajectories can have different d(r).
The parameterization was checked against the primary
[MuJoCo modeling documentation](https://mujoco.readthedocs.io/en/3.15.0/modeling.html#solver-parameters)
(installed MuJoCo3.15.0).

**Noise planning distinction / 噪声因果性：** the preserved `noise_v1` batch
used deterministic future counter-noise inside multi-tick proposed queues.
Its individual samples/native tape were time-aligned, but it is only a
**known-noise-tape diagnostic**, not a causal decision experiment. Its scope
correction is stored separately without changing old logs. The replacement
causal batch caps **both the actual dispatch proposal and the direct planner
interface to one fast tick**. Every next QP then begins from the actually
executed state and its actual past FT sample. No future FT noise sample is
available to that QP; the fixed Brake/Yield backup does not use FT/noise.
This still retains the explicitly disclosed native truth gate and known
scripted human input, so it does not create an unknown-force/deployable robust
estimator theorem.

## Practical projected-power interpretation

At the material point, let `sH=unit(fH) dot vH`. Then
`pH=-||fH|| sH`. A person can push the link **in** the force direction
(`sH>0`, negative outgoing power, H recharges) while the tool still makes
positive tangent progress. Conversely opposing motion (`sH<0`) spends BH.
QP torque correction is not synonymous with a stopped robot: report actual
post-limit delta, tool tangent progress, point/joint displacement and account
margin at the same samples. Nominal hypothetical work is not applied work.

Hard infeasibility requires a true conflict among prefix-energy, physical or
actuator rows; shape slack alone is never that conflict. Separate admission or
raw-guard no-QP, empty hard polyhedron, numerical nonconvergence, truth-prefix
rejection and successor/queue rejection. A finite failed chosen stop family does
not prove physical impossibility. Mechanism-specific proposed remedies include
reserve-aware speed planning, bounded causal sensing/model error, actuator-
consistent candidates and a jointly verified feasible-stop envelope. None is
silently enabled to turn a failed test into a pass.
