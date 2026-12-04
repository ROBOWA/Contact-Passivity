# Normal-force tracking study: pre-registered conditions and pass rules

Written and committed **before** the proposed normal-force law was run on any evaluation condition.
Branch `research/normal-force-tracking-20261204`, forked from `track/compliance` at `819ce78`.

## Question

At matched gains (D_n = D_t = 150 Ns/m) the contact-model DS ("ours", Revised50) beats the
Amanhoud constant-modulation DS on tangential/path tracking but has 2-3x its normal-force RMSE
(0.311 N vs 0.161 N original Amanhoud, 0.109 N Amanhoud + the same 50% drag feedforward).
Why, and can the method be corrected **without** adding force-error feedback, while staying
liftable by a person like the baseline?

## Hypotheses to test (diagnostics, nominal condition)

- **H1 (stiffness cancellation).** Eq. (2) feeds forward the contact model evaluated at the
  *measured* state, phi(delta, delta_dot). With an accurate model this cancels the surface reaction,
  so depth errors are restored only by d_n*k_delta = 150*80 = 12,000 N/m instead of the surface's
  38,000 N/m. Prediction: force error scales with the restoring stiffness; evaluating the model at
  the commanded state phi(delta_c, delta_c_dot) removes the penalty (restoring stiffness
  38,000 + 12,000 N/m).
  Tests: blend gamma in {0, 0.25, 0.5, 0.75, 1}; gamma = 1 with k_delta raised to 253/s (same
  restoring stiffness as the baseline, diagnostic only); linear-model prediction of each
  method's force-error spectrum from a common disturbance.
- **H2 (estimator noise).** Fluctuations come from the bias estimator. Test: freeze beta; FT noise 0.
- **H3 (shared actuation artefact).** Joint 6 chatters at the 250 Hz Nyquist rate and is
  slew-limited on ~80% of control ticks in all methods. Test: rerun all methods at 1 kHz control.

## Methods (fixed; no per-condition tuning)

| Label | Normal law | Tangential |
|---|---|---|
| `amanhoud` (baseline) | RSS2019 constant force + tank, authors' constants | DS, no FF |
| `amanhoud_mirror50` (stronger baseline) | same as baseline | + our 50% measured-drag FF |
| `ours_measured` (archived) | eq. (2), model at measured state | DS + 50% drag FF |
| `ours_reference` (proposed) | eq. (2), model at commanded state (delta_c, delta_c_dot) | DS + 50% drag FF |

All controller parameters stay at their archived values (`configs/sphere_revised50_D150_v12p5_20261203.json`,
k_m = 38,000 N/m, c_m = 40 Ns/m, k_delta = 80/s, estimator tau 0.15 s). The only change between the
two "ours" rows is where phi is evaluated. Constants tied to the 10 N task (force ramp end,
drag-FF force gates 5/8/13/15 N, model clip 15 N) scale with target/10, identically for the
mirror baseline; at 10 N they are bit-identical to the archive (verified: nominal runs reproduce
the archived Fn traces with zero difference).

## Nominal task (unchanged from the archive)

KUKA iiwa14 on an analytic sphere (R = 1 m), 80 mm material circle, 10 N, 12.5 mm/s, mu = 0.15,
k_s = 38,000 N/m, c_s = 40 Ns/m, FT noise 0.01 N (seed 3122026), 1 kHz physics, 500 Hz control,
60 s, metrics on t in [10, 60) s.

## Evaluation grid ("normal" conditions)

Full factorial, controller model fixed at k_m = 38,000 N/m (the model is never exact):

- surface stiffness k_s in {26,600, 38,000, 49,400} N/m (model error -30%, 0, +30%; the
  project's existing convention from `amanhoud_rss2019` / `revised_ds_experiment`)
- target force in {5, 10, 15} N
- wiping speed in {12.5, 25} mm/s
- friction mu in {0.15, 0.30}

= 36 conditions x 4 methods. One-at-a-time additions around nominal: FT noise 0.05 N, three noise
seeds at each noise level, 1 kHz control.

## Metrics

Primary (window [10, 60) s): normal-force RMSE vs target (true contact force); signed tangential
speed RMSE vs target; loaded radius RMS. Secondary: Fn mean/std/p95/max error, measured-force RMSE,
contact fraction, first-contact peak, settling time, slew-limited fraction, sweep angle.

## Pass rules (decided now)

1. **Main claim** ("ours beats the baseline on both normal and tangential tracking"):
   `ours_reference` has lower Fn RMSE **and** lower speed RMSE **and** lower radius RMS than
   `amanhoud` in **all 36** grid conditions, with contact fraction no lower than the baseline's
   minus 1 percentage point. Any failed/aborted run counts as a loss.
2. **Stronger baseline** (`amanhoud_mirror50`): reported condition by condition; win count and
   median RMSE ratio stated, whether favourable or not.
3. **No cherry-picking**: every run in the grid is reported in `GRID_RESULTS.csv`; nothing is dropped.

## Compliance protocol (human point force on link 6, the existing human point)

- Lift: upward force, onset 20 s, rise 0.5 s, hold 1.0 s, release 0.5 s, peak in
  {6, 8, 9, 10, 11, 12, 13, 14, 16, 20} N; plus the existing `lift_release` protocol (14 N, 0.5/0.25/0.5 s).
- Lateral push: 1.5 N along (1, -1, 0)/sqrt(2), 0.3/1.0/0.3 s at 20 s.
- Metrics: lifted off (gap > 0), max displacement of the human point along the force, recovery
  time to |Fn - target| < 0.5 N held 0.5 s after release, post-release peak force.
- **Rule:** `ours_reference` must lift off at a human force no more than 1 N above the baseline's
  lift-off force, and must recover after release. No force-error integrator may be added.

## Addendum 1 (written after the nominal diagnostics, before any run below)

Diagnostics showed that, in the archived setup, the 500 Hz normal-force fluctuation of every
method is driven by a shared artefact: joint 6 chatters at the 250 Hz Nyquist rate and is
slew-limited on ~80% of control ticks (at 1 kHz control all methods fall to 0.003-0.012 N RMSE).
The archived arm also has zero joint armature, friction and damping. To make sure the result does
not rest on that artefact, the following are added. Parameters are fixed here, not tuned.

**Realistic arm** (all methods; controllers do not compensate friction/damping; armature enters
the mass matrix they already use): residual values after the iiwa's own joint-torque loop,
armature = [0.2, 0.2, 0.1, 0.1, 0.05, 0.05, 0.02] kg m^2,
Coulomb friction = [0.3, 0.3, 0.2, 0.2, 0.1, 0.1, 0.05] N m,
viscous damping = [0.1, 0.1, 0.05, 0.05, 0.02, 0.02, 0.01] N m s/rad.

- **R-grid**: the same 36 conditions x 4 methods on the realistic arm at **1 kHz** control.
  Pass rule 1 (main claim vs `amanhoud`, all 36) is applied to it separately.
- **R-nominal**: realistic arm at 500 Hz and at 1 kHz, nominal task, 4 methods.

**Known-geometry stress test** (realistic arm, 1 kHz, nominal task, 4 methods). The method
assumes the gap s is known; here the true surface differs from the controllers' sphere along
its normal by h(arc position): offset +0.1 mm, offset -0.1 mm, waviness 50 um amplitude at
20 mm and at 80 mm wavelength. Expected from the 1-DOF analysis: a depth-based law transmits
height errors faster than the estimator (~1 Hz) as force error, while the constant-force
baseline transmits mostly d_n*dh/dt. **No pass rule**; reported as a limitation whichever way
it comes out.

## Addendum 2 (written after Addendum 1's nominal runs, before any run below)

Addendum 1's arm does not produce a wiping task: with its Coulomb friction every method stalls
(mean speed 1.4 mm/s vs 12.5 mm/s target on the nominal task), so its grid was stopped after
the first runs and is reported only as "stalled, uninformative". Its +0.1 mm offset case also
showed that contact is never confirmed when the true surface is higher than the model (both of
our laws; a contact-logic limitation, reported).

Corrected arm: the same armature and damping, Coulomb friction scaled by a factor s.
**Feasibility rule (baseline only, decided now):** run `amanhoud` on the nominal task for
s in {0.1, 0.2, 0.3}; pick the largest s for which its mean speed on [10, 15) s is at least
80% of its ideal-arm value (4.4 mm/s -> >= 3.5 mm/s). No other method is run for this choice.

Then, with that arm, **at the archived 500 Hz rate**: the same 36 conditions x 4 methods
(pass rule 1 applied separately), the nominal task at 1 kHz, and the four geometry stress cases
(no pass rule).

**Addendum 2 outcome (baseline-only feasibility check, 15 s nominal):** amanhoud mean speed
2.82 / 2.48 / 2.27 mm/s for s = 0.1 / 0.2 / 0.3, and 3.29 mm/s even for s = 0 (armature and
damping only), all below the 3.5 mm/s bar. Armature enters the mass matrix used by the shared
orientation/posture controllers and changes the task itself, so **no corrected arm is adopted**
and Addendum 2's grid is not run.

## Addendum 3 (written before any run below)

To test whether the grid verdict depends on the shared 500 Hz joint-6 chatter, repeat the same
36 conditions x 4 methods on the **archived arm at 1 kHz control** (chatter absent at nominal:
slew-limited ticks 0-8%). Pass rule 1 is applied separately. Force errors are expected to be
small for every method, so ratios are reported alongside absolute values.
