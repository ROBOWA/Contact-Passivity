# Independent third-input screen causal review — 2026-11-20

**The first C K400 correction is forced by the human HOCBF row while the field is exactly inactive. A candidate02 has the same early correction/contact-loss pattern and reaches its later human guard at Fn=0/search. Its completed guard/recovery is therefore not a contact-preserving precedent for C.**

C cwd `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`, branch `track/compliance`, asserted. Read-only raw-record/algebra review; only this review file was written. No dynamics, replay, kinematics, solver, agent or controller/harness changes.

C case: `results/track-compliance/outputs/force_field_v1/advisor_three_pushes/exploration/w1_gain0p1_strong/A_completed_K400_opposed`. A reference: `/Users/carl/code/contactPassivity/results/worktrees/track-failure/results/track-failure/outputs/stage13_advisor_continuous_20261120/candidate_02/run`. Both strong inputs begin at 31.181 s: K400 planar spring, D0, 15 mm offset opposing the actual planar tangent, 0.25/1.2/0.25 s ramp/hold/release. C field is fixed weight 1/gain 0.1, deadband 0.1 N, cap 0.04 m/s. The C screen resumes a quiet prefix and is not a final mission.

## First intervention: 31.209 s, onset +28 ms

At C fast index 8029 / native index 32116:

- H source bank **7.992444039 mJ**, shaped theta **1.150280 mJ**, raw theta **1.461497738 mJ**. Raw H guard gap remains **+6.530946301 mJ**; E guard gap is +2.981655485 J. This is derivative shaping near full H, not reserve exhaustion.
- Actual force **0.072771207 N**; field `active=false`, effective weight **0**, target **[0,0,0]**. Saved `H=H0` exactly and `g=0` exactly. The field contributes nothing to this QP cost.
- Actual pH **1.064278263 mW**. With lambda_H=[4,4], the saved row is `dpH + 8*pH + AH*delta <= 16*(H−thetaQP) + sigmaH`.
- Nominal model LHS **0.117118938872 W/s**, budget **0.109474624622 W/s**: nominal exceeds the row by **0.007644314251 W/s**. The nominal delta=0 lies inside the saved actuator amplitude/slew box, but cannot satisfy this human row within the available slack budget.
- L1 optimum **0**; sigmaH **1e-8**; represented actual correction peak **0.236775201 Nm**. Saved `AH*delta = −0.007644304251 W/s`, leaving executed affine LHS **0.109474634622 W/s**, exactly budget+sigmaH within rounding. Saved active soft row is `human_HOCBF`; controller soft row has 596.314 W margin. Saved physical active-row names are empty.
- Fn is **9.860413073 N**, endpoint peak 9.859647881 N, following 9.972917981 N on the previous nominal tick. Supervisor remains Track, controller phase slide.

Source: frozen [dual_fast_step.py:328](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/dual_fast_step.py#L328) discloses approximate native-contact acceleration; lines 341–345 form the frozen-contact power derivative, line 359 forms the bound. [dual_candidate_qp.py:204](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/dual_candidate_qp.py#L204) solves L1; lines 215–216 set `slack_budget=f1+1e-8`. Thus zero L1 slack does not mean zero intervention. [force_field.py:74](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution/kuka_table_sim/force_field.py#L74) sets zero activation below deadband; line 103 returns the original tracking cost when inactive.

The initial psi is positive: `4*(H−thetaQP)−pH = +26.304378 mW`. Executed affine dpH is 0.100960409 W/s; measured next-1ms dpH is 0.103484059 W/s, a +0.002523651 W/s gap. The saved local row is approximate; it is not a native continuous-time invariant. This first intervention requires neither an invalid initial psi nor positive L1 optimum.

## Subsequent actual C chronology

| Time, s | H, mJ | Field effective weight | Peak delta, Nm | Fn, N | Human soft row tight? |
|---|---:|---:|---:|---:|---|
| 31.208 | 7.993442 | 0 | 0 | 9.972918 | nominal feasible |
| 31.209 | 7.992444 | 0 | 0.236775 | 9.860413 | yes |
| 31.212 | 7.988827 | 0 | 0.578155 | 9.476887 | yes |
| 31.213 | 7.987418 | 0.000003253 | 0.571079 | 9.276012 | yes |
| 31.241 | 7.911004 | 0.578128 | 0.324871 | 4.705805 | yes |
| 31.246 | 7.890616 | 0.825000 | 0.406306 | 3.977198 | no |
| 31.251 | 7.869292 | 0.976350 | 0.556891 | 1.417327 | no |
| 31.269 | 7.875148 | 1 | 0.460984 | 0.597619 | no |

The first four corrected fast commands precede field activation. Later, field cost can materially change the chosen correction: at 31.251 s the nominal human LHS is already feasible (0.095681394 versus budget 0.107497475 W/s), while the chosen correction drives it to −0.133851669 W/s. The actuator box still contains zero. Full hard affine matrices/duals are not saved, so this is evidence of later objective influence, not an independently solved field-OFF counterfactual or exclusive attribution of the eventual contact loss.

C first falls below 5 N at 31.239 s and below 1 N at 31.253 s, in controller phase search. The preserved engine result stops at 31.270 s after the observational contact-quality trigger; 17 ms below 1 N are present in the last committed batch. Final H is **7.884992333 mJ** (minimum 7.843205281 mJ), and no actual human guard occurred. All solved strong QPs have L1 optimum zero. I centrally revalidated all 89 saved strong objective/sample records (57 active), using actual source force/time/body/local point and represented native torque; first saved delta equals actual torque−nominal exactly. No FD stencil or native counterfactual was rerun.

## What A actually establishes

| Actual strong-onset quantity | C quiet-prefix screen | A completed candidate02 |
|---|---:|---:|
| Raw vH world XYZ, mm/s | [14.413174,−2.559612,−7.542891] | [14.057468,−2.540083,−7.043790] |
| Raw speed, mm/s | 16.467738 | 15.927316 |
| Velocity along own opposing axis, mm/s | −14.638689 | −14.285112 |
| Reference phase, rad | 4.601804919 | 4.506091063 |
| H / Fn at onset | 8 mJ / 9.986353 N | 8 mJ / 9.985594 N |
| First correction | 31.209 s | 31.209 s |
| First-correction nominal LHS / budget, W/s | 0.117118939 / 0.109474625 | 0.114367756 / 0.109477680 |
| First-correction delta peak, Nm | 0.236775201 | 0.148908278 |

A's pre-install input-record velocity differs slightly from its actual onset velocity because installation precedes onset by 1 ms; both are close to C, not a substantially slower onset. Pose and governed phase/history differ, so A is not the exact C field-OFF counterfactual.

More importantly, A first falls below 5 N at **31.240 s**, below 1 N at **31.252 s**, and reaches zero at **31.2625 s**. During its strong window it spends **1.23525 s below 1 N**, longest continuous stretch **0.852 s**. Its later first human guard at **32.091 s** has **Fn=0, controller phase search**. Native endpoint force also reaches zero; independently saved `15−Fn` margins match the raw force exactly. A's reported maximum Fn=10.019 N is an upper-peak statement, not evidence of sustained contact. These reference observations explain why copying its input parameters does not supply C's stronger quality requirement.

## Bounded conclusion and provenance

Primary HOCBF derivative shaping is the proximate first correction in both traces. C field cost activates afterward and may affect the later path. The evidence rejects this K400 regime for C's contact-quality goal; it does not establish nonexistence of a suitable input. Future input screening should evaluate the actual onset force/power rate and resulting normal-force coupling: here a nominal derivative-row budget of about 0.1095 W/s is exceeded after only 28 ms and 7.556 µJ spent. A larger H-bank debit or an eventual raw guard is not required for early physical disruption.

Immutable SHA-256 bindings (C files are relative to the C case; A files to the authorized A reference):

| Artifact | SHA-256 |
|---|---|
| C run/physical_log.npz | `76f14c59c168e9e2c2c0df63f5ffe3959e93bea1277226eff3b07b2f9933b238` |
| C run/ticks.json | `2909c913722963b74c7b382712c8e049359e361ee699b539bdee9c6ddf6ece23` |
| C run/inputs.json | `366c5bc04d70c734f9be472971cc2182c68748e22160fbb2eea65a6ccafbae6e` |
| C engine_result.json | `fc3237a122971bf5a511c85030023a44772be5a402345746000bb8959025b2fc` |
| A run/physical_log.npz | `bb96aada84bd412cc5b12b8314299022a8b6a88fb501f11cf249fb9aab5e9028` |
| A run/ticks.json | `5ddd8f47d548259ba09ca42689cfd5a377065deae3bbbd0b3d1ec66b7783936f` |

A remains reference evidence, never a C result. No C final-run pass or final movie-SHA review is claimed.
