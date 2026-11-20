Observational pilot review — saved actual data only

Current status: the appended extension reviews finished02, stopped03 and D50_hold3. Earlier statements that pilot02 medium was pending apply only to the original frozen cutoff.

Pilot01 demonstrates the intended force-following sign, but its sideways medium input is unsuitable for final advisor footage at this phase: table force dips to 5.466 N, then overshoots 15 N, with a repeating fast torque/correction pattern despite a smooth hand force. This is a local suitability finding from an interrupted prefix, not a general stability verdict. Pilot02's frozen prefix contains a clean weak interaction and ends exactly at medium onset; it provides no medium-response comparison yet.

C cwd /Users/carl/code/contactPassivity/results/worktrees/track-compliance and branch track/compliance were asserted. Analysis used existing advisor_three_pushes output files only, with no simulator, experiment, replay, installation, or source modification. Only this report was written. Snapshot capture: 2026-11-20T10:40:01.266861+00:00. Both physical/tick pairs align at four native samples per 1 ms control tick, with no native time gaps.

| Frozen prefix | Actual saved coverage | Limitation |
| --- | --- | --- |
| exploration/medium_default_01 | 14,000 native rows / 3,500 ticks; start 23.180000000019668 s; last native row starts 26.67975000003638 s and ends 26.68000000003638 s | Only 0.399 s of the 1 s medium window, including its 0.3 s ramp. STOP.json records SIGINT after Fn>15; this is an external diagnostic stop, not a controller transition. |
| exploration/medium_default_02 | 11,204 rows / 2,801 ticks; last row starts 25.98075000003304 s and ends 25.981000000033042 s | Medium is declared to begin at 25.98100000003304 s, at the saved boundary. No nonzero medium force is saved. Newer checkpoint time 26.01000000003318 s is not physical evidence for that suffix. |

Pilot01's newer checkpoint reaches 26.890 s, but the physical QA below stops at the hashed native cutoff. Every saved tick remains Track, with no E/H guard. All task_verified_execution flags are true; unexpected-contact counts are zero. These recorded verification flags coexist with an actual native force overshoot because the native upper-force policy is advisory.

Pilot01 applies a fixed planar spring/damper at the recorded link4 material point: K=30 N/m, D=3 Ns/m, 20 mm sideways anchor offset, 0.3/0.4/0.3 s quintic ramp/hold/release, onset 26.28100000003447 s. Its world force is approximately [−0.318,+0.482,0] N near cutoff, with peak magnitude 0.585806 N. Force Z and field-target Z are exactly zero.

The field records weight=1000, gain=0.01 m/s/N, deadband=0.1 N, full activation=1 N and target bound=0.04 m/s. In this prefix its effective weight peaks at 574.280 and its target speed at only 3.340 mm/s. Thus the observed disturbance is modest and the target is far below its bound; that alone does not ensure good normal regulation.

| Pilot01 observation | Saved measurement |
| --- | --- |
| Material point motion during 0.399 s medium prefix | ΔXYZ=[+0.194,+0.700,+0.250] mm; point-speed peak 4.344 mm/s |
| Point motion in final 100 ms | ΔXYZ=[−0.149,+0.243,+0.094] mm; mean force/velocity cosine 0.949 |
| Signed human power | pH=−F·v ranges −1.720 to +0.269 mW |
| Actual work / H | Wout=0.008519 mJ; Win=0.304869 mJ; H minimum 7.991481 mJ, restored to cap 8 mJ; spill 0.296350 mJ |
| Executed QP correction | 302 of 399 ticks exceed 0.01 Nm; peak 0.489262 Nm; first at 26.378000000034938 s |
| Normal regulation | Fn 9.992→5.466→15.940 N; endpoint peak 15.946 N; first native Fn>15 at 26.63400000003616 s |
| Actual excess-force exposure | 150 native rows, totaling 37.5 ms above 15 N, within the saved prefix |
| Tool/task-port normal motion | Native task vz ranges −2.277 to +1.025 mm/s; integrated signed vz is −0.08249 mm |
| Contact state | All saved rows remain internal slide, contact_model_stable=true and slide_valid=true |

The last-100-ms sign is consistent with yielding in the applied-force direction: F·v>0, hence outgoing-positive pH<0 and incoming human work refills H. H recovery here is not a payment. The material point's positive Z motion is distinct from the tool/task port's downward normal motion; it should not be interpreted as tool lift. A planar force at link4 can couple through arm motion into table compression. The stable/slide flags identify continuing contact, not good 10 N regulation.

The oscillation evidence is stronger than a large correction magnitude alone:

- Over the equal 399 ms pre-push window, QP correction is zero and maximum recorded torque slew is 1.04 Nm/s. During the medium prefix, maximum slew reaches 300 Nm/s on 12 control ticks, all within the final 100 ms.
- At 26.664/665/666/667 s, joint-4 corrections are approximately −0.052/−0.193/−0.246/−0.479 Nm. A similar four-tick pattern repeats through cutoff. Actual native actuator torque agrees with the recorded commanded torque; this is not only an unexecuted QP trace.
- The final 100 ms joint-4 correction has a 250 Hz dominant component after linear detrending and Hann windowing. Actual joint-4 torque has detrended RMS 0.0903 Nm and range 14.033–14.444 Nm. Its spectrum also contains slower components, so “the whole response is 250 Hz” would overstate the evidence.
- The human-force magnitude changes only about 0.0081 N in total variation over those 100 ms. Fn has about 13.26 N total variation at 1 ms sampling, superposed on its upward drift. Smooth input magnitude has not produced smooth regulation.
- From 1 ms sampled actual material-point velocity, finite-difference jerk p95/maximum is 50.25/91.51 m/s³ during the medium prefix, versus 0.00120/0.00120 m/s³ in the preceding equal window. These are sampling-dependent estimates, not certified continuous jerk bounds. Net point motion remains submillimeter.

Six QP records identify an active affine endpoint upper-force row; no active soft energy rows are recorded. The field objective, torque shaping, normal servo and force constraints are interacting. A single recorded trajectory cannot isolate which mechanism causes the fast pattern. A small reported correction also omits changes in the shaped nominal: at cutoff joint-4 requested/shaped-nominal/executed torque is 31.411/14.655/14.172 Nm. Suitability should be judged from actual motion, torque and contact force together.

Pilot02's weak interaction is a clean low-correction reference: full 0.6 s window, peak human force 0.029211 N, Wout=0.048712 mJ, zero QP correction and zero field activation because force stays below the 0.1 N deadband. Fn stays 9.987480–10.006740 N with stable slide throughout. H falls to 7.951288 mJ and is full again by the frozen prefix end. This verifies weak behavior; it does not exercise the active field.

Pilot02 declares medium K=45 N/m, D=3 Ns/m, 20 mm offset and 0.2/0.3/0.2 s timing, directed along world [0.85,0.527,0]. Its logged onset tangent is [0.6431,0.7658,0], so the selected direction is about 18.18° from that tangent, rather than exactly tangent. The onset declaration is available; the resulting medium physical response is not in this frozen prefix.

A reasonable input-only direction/phase suggestion is to favor the measured planar tangent at installation over a sideways steering demand, with a fixed smoothly ramped force program thereafter. Select phase using both link-point velocity and settled tool normal force/velocity: pilot01's near-zero onset link vz did not prevent normal coupling. If direction must rotate, prescribe a continuous rotation with smooth entry/exit rather than a direction jump. The current quintic 0.3 s ramp already supplies a smooth magnitude, so changing magnitude smoothness alone has no demonstrated remedy here. These are untested suggestions from the observed coupling; no profile, controller or policy was changed, and pilot02 medium is not claimed successful.

Hashes below identify the exact byte snapshots, relative to each pilot directory. No full events stream was needed.

| File | Pilot01 SHA256 | Pilot02 SHA256 |
| --- | --- | --- |
| run/physical_log.npz | 51bc4d4ba75b08eaa7db88c3855a1dc5accb48fc3ed33f93effd6dd7b2aa5e91 | b85bd3fe6497ed960ddd80ba296a3293f84cf9e2cb7939bafefef430164c57c2 |
| run/ticks.json | 8191e10ac502fdf0c9388df666021a031e517219f9fba221afbf790b19aadad8 | 25592d969468afff065cf3d696d3712f058c6335f8671f6f1666b6389724065c |
| run/inputs.json | c3b9cb1b864da864802b09668f0c11dd1a12cf03a95928eadcfc1b86918d8cb1 | 27484d64920df3a0f6e39f61acbcab811002648ff7b9a4188eb1f5603c889edd |
| run/checkpoint.json | f1af0caed44b1d9dc64961280d508609725181e14e79d296143dbfad089433d2 | ad54e2b7fbac634f2a2a7bd9e5f58c98ed6928d0d404cba765c8a58b0d999cb3 |
| RECIPE.json | cfccff5e498567e09d6c6ef3c014ed4a353668a011cb986ac2a15d80b7323bdb | ba9de0cde15bf9ab39956ca98c53fe2cfd4cc8a6d23a2f20c9864c204c66bfb4 |

Pilot01 STOP.json SHA256: 5d7ac4c2d5e6b140a9c3a59a87cdb8e09169c250069aad00d31a12d6421ff002. Frozen field source SHA256: 489a022db9162f35cdfd753e0555969ed64f078d1cc6687b53ae338e68e28128. This review does not assess an encoded movie or any unsaved suffix.

Extension captured 2026-11-20T10:58:12.226394+00:00; finished02 supersedes its earlier partial-prefix status above. All reviews in this document are pilot reviews and count as neither of the user's two final independent review rounds. medium04 and D20 remain unselected screens and are not assessed here.

| Actual interaction | Observed input duration | Force peak / Z peak N | Field active control ticks / peak effective weight | QP δ>0.01 ticks / peak Nm | Actual physical result |
| --- | --- | --- | --- | --- | --- |
| finished02 medium, planar K45/D3 | Full 0.700 s | 0.8422 / 0 | 594 / 959.26 | 587 / 0.4923 | Fn 8.782–15.356 N; no contact loss; 205.5 ms native start samples above 15 N |
| stopped03 medium, K35/D3 rank-one along [0.6241,0.7442,0.2381] | 0.609 s of 1.0 s | 0.6576 / +0.1565 | 522 / 715.73 | 517 / 0.6000 | Fn<1 at 26.386 s, zero at 26.391 s; internal SEARCH; supervisory Track |
| D50_hold3, stationary planar pure damper | 0.249 s of 3.8 s | 0.1790 / 0 | 121 / 5.899 | 112 / 0.5856 | Fn<1 at 28.418 s, zero at 28.42675 s; internal SEARCH; supervisory Track |

The finished02 physical and tick hashes independently match READBACK.json. Its raw end is 27.98100000004259 s, 19,204 native rows. Medium moves the material point about [2.322,1.859,0.204] mm and records Wout=0.022956 mJ, Win=2.443613 mJ; H minimum is 7.977044 mJ. It meets the medium-correction/Track subgoal and fails the desired native upper-force quality. Native interval-start Fn>15 totals 822 rows=205.5 ms; READBACK's 205.75 ms includes a different endpoint convention. Stable slide is true throughout; summary.checks.Track_force_hard_band=true is not evidence of native Fn≤15 under the advisory policy.

The stopped03 prefix ends 26.59000000003595 s, 13,640 rows. The first low-contact sample is 405 ms after medium onset. H stays exactly 8 mJ during medium; Wout=0 and Win/spill=1.131214 mJ. At first Fn<1, actual force is [0.3997,0.4766,0.1525] N and δ=0.5114 Nm. Link-point motion is [+1.378,+1.593,+0.438] mm while the tool/task normal velocity reaches +7.484 mm/s. The input explicitly contains an upward component, and the field's velocity target follows it. This gives a simple contact-unloading mechanism consistent with the observed upward tool motion; nominal regulation, the input and the QP jointly determine the response. Rank-one K/D does not make the QP objective rank-one.

The D50 branch retains the full original prefix; its saved raw end is 28.430000000044735 s, 21,000 rows. Only part of its 0.4 s ramp is observed, with none of the proposed 3 s hold. Since K=0 and the anchor is stationary, the physical law is F=−50*w(t)*P*v and outgoing pH=50*w(t)*||P*v||². The native identity error is <6.6e-19 W. Wout is only 0.178485 mJ, leaving H=7.821515 mJ at raw end. This is a velocity-dependent damper, not a constant opposing-force or guaranteed budget-drain program.

The field really is active in D50: first at 28.309 s, before first meaningful δ at 28.318 s. Its target peaks at just 0.01055 mm/s and effective weight at 5.899, yet correction reaches 0.5856 Nm. The full vector velocity objective penalizes departure from that near-zero target, including the zero normal target, rather than merely adding a force-proportional torque. “Small force/target means negligible controller intervention” is unsupported. At first contact loss H=7.831984 mJ against raw_H=1.170541 mJ, with field.active=true. Actual contact loss occurs well before any observed budget trigger.

QP patterns differ across these inputs; pilot01's 4 ms pattern should not be generalized. In finished02's initial medium transient, peak δ rises 0.4601→0.4858→0.4923→0.4754→0.4336 Nm over 26.052–26.056 s; after release it returns to zero. There are 189 active affine endpoint-force rows, no active soft energy rows, and no 300 Nm/s slew samples. In 03, δ reaches 0.600 Nm for two ticks during contact loss, with seven 300 Nm/s slew samples; the final eight samples vary smoothly rather than repeating pilot01's pattern. D50 has three slew-limit samples and a broad δ peak 0.57695→0.58562→0.56923→0.53346 Nm near 28.420–28.423 s, not established persistent high-frequency chatter.

No reviewed extension trace has a raw E/H guard or physical Brake. Minimum E-minus-raw-threshold gaps exceed 2.93 J. H remains far above raw_H: finished02 medium raw_H≤1.162873 mJ, 03 medium raw_H=1.15 mJ, D50 raw_H≤1.234024 mJ. The STOP records describe interrupted compute for physical quality, not a supervisory safety transition. Queue-shortening attempts identify a prospective nonzero optimum and replan at the unchanged source; they are not actual guards.

The direct deficiencies to address in selecting input/presentation are native-force overshoot despite stable contact, contact unloading despite full H, and confusing a damped physical input with a prescribed force/drain. The traces establish field activation, commands and resulting motion; they do not isolate a field-only causal effect. No matched OFF intervention was supplied or run for these comparisons. Claims of either “the field alone caused failure” or “the field was inactive” would exceed the evidence.

The reviewed 960×600 presentation/scene_preview.png is an actual03 frame, not an encoded final-movie review. The oblique view exposes arm, tip and tabletop, but the pedestal and table legs run through the bottom frame, the material-point label overlaps the upper arm and competes with its small magenta marker, and the dark checker floor occupies substantial space. The tool/table separation is difficult to judge without a contact marker, native Fn readout and a timestamp; a single frame cannot establish contact timing. Preserve geometry without exaggeration, use a locked three-quarter camera with deliberate margins, place point labels in a reserved gutter with short leaders, show a small tool-contact marker and a force arrow anchored at the actual material point, and reserve a clean right column for native force/H/raw-threshold/Fn plots with one synchronized time cursor. Use a compact header for clock, speed and actual supervisory mode, with internal SEARCH shown separately. Keep the actual force scale and any cap explicit.

| Frozen data under exploration/ | Raw end s | physical_log.npz SHA256 | ticks.json SHA256 |
| --- | --- | --- | --- |
| medium_default_02 | 27.98100000004259 | 00f3948bfb48f1f1b561dc96f424464aabff6749b8c36991b0a9158fa3f155ab | 68a99f008a87331820141b4c09f2ea166a4dbccbc33afa33cf8587033223968f |
| medium_default_03 | 26.59000000003595 | 128f3e3faede7d4729eaeee5ec96e5407586fd462b269d8cc51c8ec85e46c81f | 18198752a390a28764525418e6325bab00bf52dbf80085d312671741cb8670ff |
| damping_default_r2/D50_hold3 | 28.430000000044735 | 0909f23a3056b754731cd78e4efad5d8217476cc4e828586c0163b02338efbbe | 9ed2021052d3143992472847bb86c2ce50976a66bde5958388f18b85c51c3fcc |

Preview SHA256: 8122b67e59d95c8fd96c2067b3515e09a5c9eb12f275094c19fb4241445fd240. Native data were read without physics or controller changes. This extension does not approve any final video.
