# Why the contact-model DS did not improve normal-force tracking, and a fix

Branch `research/normal-force-tracking-20261204` (forked from `track/compliance` @ `819ce78`).
Everything below was run with `kuka_table_sim/nf_runner.py`, which reproduces the archived D = 150
runs **exactly** (zero difference in the Fn trace over all 60,000 steps for all three methods).
Conditions and pass rules were committed before the proposed law was evaluated
(`PRE_REGISTRATION.md`, three addenda, each committed before its runs).

## 1. Short answer

- **Cause (confirmed).** Eq. (2) feeds forward the contact model evaluated at the **measured**
  depth, phi(delta, delta_dot). The model is accurate (prediction error 0.007 N RMS), so this term
  cancels the surface's own reaction. A depth error is then restored only by the DS term
  d_n k_delta = 150 x 80 = **12,000 N/m**, instead of the surface's **38,000 N/m** that the
  constant-force baseline keeps. The normal loop becomes soft and lightly damped (undamped frequency 6.8 Hz with
  m_eff = 6.6 kg; measured force-error peak 5.4 Hz), and a slow force disturbance becomes 3.2x more force error.
  The other agent's explanation (only ~32% of the restoring action is left) is the same mechanism and is correct.
- **Not the cause:** the estimator (frozen beta: 0.308 N vs 0.311 N) and FT noise (noise-free: 0.312 N).
- **Fix (one line, same gains, no new feedback).** Evaluate the same contact model at the
  **commanded** state, phi(delta_c, delta_c_dot). The feedforward becomes the model's prediction
  of the force at the planned depth (= F_ref in steady contact), the surface stiffness is no longer
  cancelled, and the restoring stiffness becomes 38,000 + 12,000 = 50,000 N/m. The contact model
  and the online estimator are kept exactly as they are: they still set the target depth
  delta_c = (F_ref - beta_hat)/k_m and the feedforward.
- **Nominal task (archived setup):** normal-force RMSE **0.085 N** vs 0.161 N (Amanhoud),
  0.109 N (Amanhoud + our drag FF) and 0.311 N (archived law); tangential speed RMSE 4.94 vs
  8.23 mm/s; loaded radius RMS 0.045 vs 9.2 mm. Same D = 150 Ns/m for all.
- **Normal conditions (pre-registered 36-condition grid, run at 500 Hz and again at 1 kHz):**
  the strict rule "better than Amanhoud on force, speed **and** radius in all 36" is **not met**
  (28/36 at 500 Hz, 20/36 at 1 kHz). Speed and radius are better almost everywhere (34-35/36,
  36/36). The force losses are cells where Amanhoud moves much slower than our method: at
  500 Hz it nearly stops (2.0-5.7 mm/s); at 1 kHz it is 11-43% slower and 14 of the 15 force
  losses are differences of 0.0007-0.009 N (the 15th is the 15 N estimator-bound cell below). **At matched speed** (Amanhoud + our drag FF) the proposed law has lower force
  error in **32/36 (500 Hz) and 33/36 (1 kHz)**, median RMSE ratio 0.83 / 0.76; the exceptions are a
  fixable estimator-bound issue at 15 N and stick-slip stall cells.
- **The archived law is fragile, the proposed one is not.** The archived law beats Amanhoud on
  force in only 4/36 cells and **collapses when the surface is 30% softer than the model** (mean
  force ~2 N at a 10 N target): k_s - k_m + 12,000 = 600 N/m leaves almost no restoring stiffness.
  The proposed law beats the archived law on force in 36/36 cells at both rates.
- **Compliance trade-off (my pre-registered rule is not met).** A person lifting at link 6
  detaches the proposed law at 9-10 N, the baseline at 6-8 N and the archived law at <= 6 N.
  Below that force the proposed law holds light contact (~2 N) and returns to 10 N within 0.5 s
  of release without overshoot (the baseline lands at 13.6-14.2 N). After a full lift-off both
  of our laws re-approach at the archived 6 mm/s cap, so they do not return within 8 s.
  The archived law's large compliance and its poor force tracking are the same property.

## 2. The change

Paper eq. (2), only the evaluation point of the model term changes:

    archived:  F_n = d_n (v_delta,DS - delta_dot) + (1 - a_n) psi F_touch + a_n phi(delta,   delta_dot)
    proposed:  F_n = d_n (v_delta,DS - delta_dot) + (1 - a_n) psi F_touch + a_n phi(delta_c, delta_c_dot)

`a_n` (depth/contact gating), the estimator, delta_c, the tangential law and all gains are
unchanged. In Sec. II-D keep phi(delta, delta_dot) for **predicting the surface reaction** in
the one-step model; only the controller's feedforward moves to the commanded state.
Code: `OursDS(ff_eval='reference')` in `kuka_table_sim/nf_runner.py`.

## 3. Evidence for the cause (nominal task, archived setup)

| Variant | restoring stiffness (kN/m) | Fn RMSE measured (N) | 1-DOF prediction (N) |
|---|---:|---:|---:|
| Archived law (model at measured depth, gamma = 1) | 12 | 0.311 | 0.309 |
| Blend gamma = 0.75 | 21.5 | 0.190 | 0.183 |
| Blend gamma = 0.5 | 31 | 0.138 | 0.134 |
| Blend gamma = 0.25 | 40.5 | 0.103 | 0.105 |
| **Proposed (model at commanded depth, gamma = 0)** | **50** | **0.085** | **0.089** |
| Archived law with k_delta = 253/s (diagnostic only) | 38 | 0.118 | 0.115 |
| Amanhoud + drag FF (reference for the disturbance) | 38 | 0.109 | 0.109 |
| Archived law, estimator frozen | 12 | 0.308 | - |
| Archived law, FT noise 0 | 12 | 0.312 | - |

The 1-DOF model (`nf_linear.py`) uses m_eff = 6.6 kg computed from MuJoCo, the 1 ms mean ZOH
delay and the disturbance spectrum inferred from the mirror50 run; nothing is fitted. It predicts
every variant within 4% (Fig. 3). The proposed law shows a small extra 1-2 Hz component that the
model does not capture.

![mechanism](fig3_mechanism.png)

## 4. Nominal task: tangential speed and normal force

![nominal 500 Hz](fig1_speed_force_nominal_500Hz.png)

![nominal 1 kHz](fig2_speed_force_nominal_1kHz.png)

Tables for these and all other runs: `TABLES.md`; every run: `GRID_RESULTS.csv`.

**A shared artefact to know about.** In the archived setup, joint 6 chatters at the 250 Hz
Nyquist rate of the 500 Hz loop and is slew-limited on 75-81% of control ticks, in every method.
This chatter is the main disturbance driving the normal-force error: at 1 kHz control (same arm)
the error falls to 0.006 / 0.004 / 0.012 / **0.003** N (Amanhoud / + drag FF / archived / proposed),
with the same ranking. Noise seeds do not change the ranking: over three seeds the proposed law
stays at 0.084-0.088 N at both 0.01 N and 0.05 N FT noise (archived law 0.276-0.311 N).

## 5. Is it a normal task? Pre-registered grid

36 conditions, all methods at D_n = D_t = 150 Ns/m, controller model fixed at 38,000 N/m:
surface stiffness 26.6 / 38 / 49.4 kN/m (model error -30/0/+30%), 5 / 10 / 15 N, 12.5 / 25 mm/s,
mu 0.15 / 0.30.

| Proposed law vs | control | all 3 better (pre-registered rule) | force better | speed better | radius better | median force-RMSE ratio |
|---|---|---:|---:|---:|---:|---:|
| Amanhoud (baseline) | 500 Hz | **28/36 (rule not met)** | 30/36 | 34/36 | 36/36 | 0.77 |
| Amanhoud + our drag FF (same speed as ours) | 500 Hz | 29/36 | 32/36 | 32/36 | 36/36 | 0.83 |
| Amanhoud (baseline) | 1 kHz | **20/36 (rule not met)** | 21/36 | 35/36 | 36/36 | 0.63 |
| Amanhoud + our drag FF (same speed as ours) | 1 kHz | 30/36 | 33/36 | 33/36 | 36/36 | 0.76 |
| *for reference: archived law vs Amanhoud* | 500 Hz / 1 kHz | 4/36 / 4/36 | 4/36 / 4/36 | 31/36 / 34/36 | 36/36 | 2.73 / 4.95 |

Speed "better" against the drag-FF baseline is a tie in practice (median ratio 0.997); the two
methods share the tangential law. Per-condition values: `TABLES.md`.

![grid](fig4_grid_scatter.png)

**Why the 8 failing 500 Hz cells fail.** Six are force losses at 15 N with mu = 0.15, or at
25 mm/s with mu = 0.3, where the baseline cannot overcome friction and creeps at 2.0-5.7 mm/s
(our method moves 2-3x faster in the same cells). A nearly stationary tool has an almost
constant force (Amanhoud at 15 N: 0.0012 N RMSE, 0% slew-limited ticks). The other two are
cells where every method stalls at 2.2 mm/s; ours has the lower force error there but a
speed RMSE higher by < 0.03 mm/s.

**Why the 1 kHz cells fail.** Without the chatter there is almost no disturbance in this
simulation: in cells where the tool actually wipes, every method's force RMSE is 0.003-0.03 N, a
static offset set mostly by the friction force (cells with equal mu*F give identical numbers).
14 of the 15 force losses against Amanhoud are differences of 0.0007-0.009 N where Amanhoud
moves 11-43% slower (e.g. 15 vs 20 mm/s); at matched speed the proposed law is better in those
cells. The 15th is the 15 N estimator-bound cell (+0.093 N, see below); the 16th failure is a
speed tie in a cell where every method stalls. The large 1 kHz errors (0.2-0.98 N) are stick-slip in the stalled cells (mu = 0.3,
12.5 mm/s, 10-15 N), where the proposed law is best in 5 of 6. **So this task cannot show a
practically meaningful normal-force difference unless something disturbs the robot**; with the
archived 500 Hz disturbance the proposed law's advantage is 17-23% (median) and it never
needs to give up speed for it.

**15 N on the softest surface.** Against Amanhoud + drag FF, 3 of our 4 force losses are at
15 N on the -30% surface: the estimator's bias bound (6 N, set for 10 N) is exceeded (needed
-6.4 N), leaving a -0.1 N steady bias. Post hoc (not pre-registered), scaling the bound with
the target (9 N at 15 N) gives 0.081 / 0.101 / 0.089 / 0.033 N in those four cells, all below
Amanhoud + drag FF (0.127 / 0.131 / 0.116 / 0.044 N).

## 6. Compliance (person lifts at link 6; existing human point)

| Upward force, 1 s hold | Amanhoud | Amanhoud + drag FF | Archived law | Proposed law |
|---|---|---|---|---|
| 6 N | holds | holds | lifts off (46 mm) | holds |
| 8 N | lifts off (39 mm), back 1.7 s, lands 13.6 N | lifts off, back 1.7 s, 14.0 N | lifts off | holds (1.4 mm) |
| 9 N | lifts off, back 2.0 s, 13.9 N | lifts off, back 2.0 s, 14.2 N | lifts off | holds at ~2 N, back to 10 N in 0.5 s |
| 10-13 N | lifts off, back after 3.4-6.8 s | same | lifts off, not back within 8 s | lifts off, not back within 8 s |
| 14-20 N | lifts off, not back within 8 s | same | lifts off, not back within 8 s | lifts off, not back within 8 s |
| 1.5 N lateral push | holds | holds | holds | holds |

Once off the surface every method is resisted only by D = 150 Ns/m damping and drifts tens of
millimetres during the hold. The slow return of both of our laws comes from the archived
re-approach cap (`normal_speed_in_m_s` = 6 mm/s), not from the force law.
Pre-registered rule (lift-off within 1 N of the baseline and recovery after release): **not met**.

![compliance](fig5_compliance_lift.png)

## 7. Limitations found along the way

- **Known geometry.** If the true surface is 0.1 mm *higher* than the controller's sphere, contact
  is never confirmed (entry needs model depth > 0) and both of our laws stay at the 2 N touch
  reference (~3 N). A surface 0.1 mm lower is absorbed by the estimator. Amanhoud is unaffected.
- **Estimator bias bound** must scale with the target force (Section 5).
- **Re-approach speed** after a lift-off is capped at 6 mm/s (Section 6).
- **"Realistic arm" attempts (Addenda 1-2) were not adopted.** Adding joint friction stalled every
  method (1.4 mm/s), and even armature alone slowed the baseline below the pre-registered
  feasibility bar, because the shared orientation/posture controllers use the mass matrix. Their
  runs are listed in `TABLES.md` as uninformative.

## 8. Implications for the paper (Stage 1, hypothesis 2)

With eq. (2) changed as above, what the evidence supports at equal gains:
- lower path/radius error than Amanhoud in every condition, and faster wiping in almost all;
- lower normal-force error than Amanhoud **at matched wiping speed** in 32-33 of 36 conditions,
  robust to +/-30% contact-stiffness error (the archived law is not);
- a normal-force advantage over the plain Amanhoud baseline that is real but modest (median
  17-37% lower RMSE) and only practically visible when the robot is disturbed.

What it does not support: "better normal-force tracking than the baseline in every condition".
State two qualifications: (i) report speed alongside force, since a baseline that stops wiping
has a near-constant force; (ii) the proposed law is about as hard to lift as the force it applies
(9-10 N here), stiffer to a lifting person than the archived law and than Amanhoud (whose 3 N
force threshold lets go at 6-8 N).

## 9. Relation to the teammate's law (`track/compliance` 1e7b087, `a_n * F_ref`)

The teammate replaced `a_n * phi(delta, delta_dot)` by `a_n * F_ref`; this study uses
`a_n * phi(delta_c, delta_c_dot)`. Since delta_c = (F_ref - beta_hat)/k_m, the two are equal in
steady contact and differ only while delta_c is rate-limited or clipped. Same harness and
conditions (`grid_teammate.json`; this harness reproduces the teammate's 0.086 / 0.089 / 1.374 N
and 16.05 N peak exactly):

| Case | model at commanded depth | a_n * F_ref | archived law |
|---|---:|---:|---:|
| Nominal, Fn RMSE | 0.0851 N | 0.0855 N | 0.311 N |
| Model stiffness +25% (47.5 kN/m), Fn RMSE / peak | 0.0891 N / 10.36 N | 0.0889 N / 10.36 N | 1.374 N / 16.05 N |
| Surface -30% (26.6 kN/m), Fn RMSE | 0.0780 N | 0.0785 N | 8.716 N |
| 9 N lift | holds, min 1.85 N | holds, min 1.84 N | lifts off |
| 10 N lift | lifts off, 78.3 mm | lifts off, 78.4 mm | lifts off |

So every grid and compliance result above applies to the teammate's law as well. The choice
between the two is about wording: here the feedforward is still the contact model's prediction
(at the planned depth); in `a_n * F_ref` the model only sets delta_c.

## 10. Reproduce

```sh
cd results/worktrees/normal-force-tracking
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.nf_grids
for g in ablation evaluation grid_1khz compliance extras posthoc realistic_extra teammate; do
  $PY -m kuka_table_sim.nf_runner --grid configs/normal_force_tracking_20261204/grid_$g.json \
      --out results/normal-force-tracking/$g --jobs 6
done
$PY -m kuka_table_sim.nf_linear --runs results/normal-force-tracking/ablation \
    --qsource <archived revised50_D150 native dir> --out docs/normal_force_tracking_20261204
$PY -m kuka_table_sim.nf_report  --results results/normal-force-tracking --out docs/normal_force_tracking_20261204
$PY -m kuka_table_sim.nf_figures --results results/normal-force-tracking --out docs/normal_force_tracking_20261204
$PY -m pytest tests/test_nf_runner.py
```

Raw traces stay under `results/normal-force-tracking/` (git-ignored); one 60 s run takes 20-40 s.
