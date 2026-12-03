# Section C: two actual sphere-wiping runs

Runtime source **dd108f67351543644059942179aefcd79c450f6f**; common config `configs/sphere_wiping_20261203.json`. One cold run per method, nominal60s each, one common IK/initial state, no hidden warmup/restore/rollout. No parameter tuning, second physics attempt, horizon extension, QP/Brake, human push or rendering. Original data/code protected; listed old source and manifest hashes unchanged.

## Outcome

- Amanhoud200/500Hz: **FAILED** at observedEND0.570000s. Native tick2279, integrated2280, accepted2279. First actual contact0.566500s; true normal force15.194296796N crossed the retained15N hard bound. It remained in3N branch; no3->10 reference change, no full-load or steady-window evaluation, no.5s recovery confirmation. All accepted intervals were slew-limited, zero amplitude-limited. The last actual inner action and violatingEND were reconstructed statically; torque discrepancy0Nm and independently recomputedKV force15.194296796N. This is an actual force violation/terminal failure, not a passed contact-maintenance test. No contact exit before failure does not imply sustained contact. No single-cause attribution to clock, orientation or algorithm was established.
- Revised50% measured-drag4kHz: **COMPLETE60s/240000native intervals**, no physical/code failure, but **did not complete360degrees**. Loaded signed sweep344.371180883deg =95.658661356% circle; signed reference-circle arc480.832876431mm (actual signed azimuth arc480.849700176mm,3Dloaded polyline480.904475879mm). First360 timeNULL. No speed increase or extra duration was used to manufacture a lap.

|method|first true touch s|exits/reentries|confirmed two-end-loaded duration s|loaded interval fraction of observed run|contact-radius RMS/max mm|normal force native peak N @s|
|---|---:|---|---:|---:|---|---|
|Amanhoud|0.566500|0/0|0.003500|0.006140351|6.136099976 /6.364974675|15.194296796 @0.570000|
|Revised50|1.055000|0/0|58.945000|0.982416667|0.004371808 /0.123450336|10.002513179 @3.083000|

The failed interval's actual endpoint is retained separately. Sweep/arc include its directly observed tail0.004596341deg; accepted-native statistics use only2279START rows and are explicitly labelled. No missing tail is fabricated. The pressure impact is NOT evidence that the3N nominal target was changed to15N: the reference was still3N. `NATIVE_PEAK_WITNESSES.json` includes the original force/pose/gap/axis witness.

## Circle, actual contact geometry, plant and coordinates

World target undeformed contact circle centreC=(.55,0,.15)m, radius.080m, CCW about+worldz, task tangential reference.010m/s, nominal lap50.2654824574s. Sphere radius1m; centreS=(.55,0,-.846794863550169)m from `.15-sqrt(1-.08^2)`. This is a horizontal upper-sphere section, not a flat plane with rotated graphics or a fixed normal. Target normal tilt is4.5885657358deg.

Actual TCP/head centrex and9mm spherical head give rho=|x-S|, outwardn=(x-S)/rho, signedgap=rho-(1+.009), delta=-gap anddelta_dot=-n^T Jc*qdot. Actual selected tool-material force pointp=x-.009n, Jc=Jtcp+omega-cross-offset, and surface projectionps=S+1*n are both logged. Under compliant penetrationp is inside the ideal workpiece bydelta; **ps is not substituted for p in loaded tracking statistics**. The force is applied atp with its real COM moment. Tangential friction uses the local-plane material slipPT*Jc*qdot, not horizontal TCP speed.

Explicit unilateralKV is Fn=max(0,38000delta+40delta_dot) fordelta>0, zero otherwise; friction=-.15Fn*tanh(|sT|/.002)*sT/|sT|. It is the existing engineering plant family, not MuJoCo soft-contact equivalence. Analytic work-surface forces act **only on the tool**; no huge solid sphere is inserted around the robot base. Original scene/native non-tool collision checks remain, tool native contact is disabled so no flat-table reaction is added. There is no claim of collision modelling against a full solid sphere for other robot links.

The initial intended contact/projection point is(.63,0,.15)m. An8mm normal gap and9mm head require initial TCP(.63136,0,.166945512680353)m: tool-centrexy cannot be confused with contact-startxy. Existing IK converged in4iterations; actual initial gap7.998612928mm and target position error6.550962529micrometres. Both methods use exactly the same solvedq, zeroqdot and full60s noise bankSHA0863c0c26c1f42b587c06a4286ff8eb8b59e84575fe9ac1c4a2710490378b5df; old24s noise prefix remains bit-identical. Initial tool attitude is the old-plane quaternion[0,0,1,0], hence finite initial misalignment4.588327891deg with the new surface. It was not silently reinitialised to normal after a failure.

Fields use actualp horizontal radius and local meridian=normalize(PT*horizontal_er), azimuth=+z cross horizontal_er. Geometric velocity adaptation is explicit: p=x-rt*n givesB=nnT+(1-rt/rho)PT; lift desiredcontact-field velocity throughB^-1. Normal component is unchanged, tangent multipliedrho/(rho-rt). Thus task speed remains10mm/s at the contact-locus circle while the zero-depth tool-centre circle has radius80.72mm and reference tangent speed10.09mm/s. This is a coordinate adaptation, not force/gain/speed tuning. Amanhoud retains normalized radial coefficient1/omega pi; revised retains radial gain6/s. Their geometrical laws are not made artificially identical.

Primary along-circle speed is geometric actual contact-locus derivative `azimuth^T B vx`. True current **material slip** `azimuth^T Jc*qdot`, used by plant friction/estimation, is reported separately. They need not coincide during rapid orientation changes. Revised steady means are8.143333518 vs8.143325894mm/s respectively. This distinction is material at the failed startup and is not hidden.

## Shared AppA14-15 reference and actual orientation torque

`orientation_reference` takes the actual current tool rotation, forms the minimal world rotation taking tool+z_E to inward -n, qn=Deltaq*qmeasured, then shortest-arcSLERP(qmeasured,qn,w), w=1-tanh(5max(gap,0)); geometric contact givesw1. No independent yaw/twist angle is specified; an already-aligned tool keeps its current twist. The intended normal orientation changes with the actual sphere normal.

Both use the same finite2Hz inertia-shaped angularPD and same exact task-torque-null posture/bias compensation. The old fixed quaternion is used ONLY for commonIK, never as the live torque target. Old orientation integral is absent (no storedri); this shared implementation choice avoids a historical fixed-attitude/twist integral. Angular law is(2pi*2)^2*log(RdR^T)-2*(2pi*2)*omega, with the existing6Doperational-inertia shaping, followed by W^T mapping. Full angular-velocity damping supplies no yaw rest angle. It is not a hard pose reset, infinite stiffness, or an exact replication of the author's KDL orientation/nullspace controller.

Amanhoud updates this same reference from measured pose at200Hz and holds it for500Hz torque. Revised updates/reference/torque at4kHz. At500Hz outer commands use0-or1ms delivery latency due independent5ms/2ms clocks; raw torque holds8native steps and native actuator slew limiting still applies every250us. Orientation scores always compare actual tool+z_E with the **current native local -n**, independently of a held reference. ActualFK/torque reconstruction at606exact0.1s samples plus last-inner/failedEND diagnosis confirms the issued reference enters actual torque. Reference quaternion, true sphere normal/point and sampled raw torque reconstruction errors are0 to numerical roundoff; no old integrator/fixed-pose contribution is hidden.

|method|air actual-axis RMS/max deg|loaded RMS/max deg|steady[10,60) RMS/max deg|
|---|---|---|---|
|Amanhoud|1.716772067 /4.588327891|0.609477951 /0.658230263 (13accepted samples)|NA|
|Revised50|1.399128217 /4.588327891|0.065766840 /0.096001356|0.065851530 /0.068366158|

Revised steady material-point radius mean80.002881029mm vs tool-centre radius80.723096445mm. Material-point height mean.149735824986m vs sphere-projection height.149998078743m, reflecting physical indentation, not a fake flattened surface. Actual steady local normal tilt mean4.589941529deg (range4.589890237..4.590050494), distinct from nominal zero-depth tilt4.588565736deg.

## Algorithms, clocks and sensing

Amanhoud: outer200Hz/inner500Hz, d150, local-normal Eq33+Eq34;3N approach reference, measured wrist-normal mean of ten actual200Hzsamples crosses3N to select10N; local normal is taken at each measurement's own STARTtime before publication. No oracle true force gate, extra ramp, hysteresis or force-error integral. Paper single60J tank/initial60J/delta6J, all nominalf nonconservative; actual sampledphysical TCP power after velocity lift. Tank minimum59.963839837J, output intervention0. It failed before any3->10 switch or.5s force settling. Default500Hz public launch provenance/uncertainty remains as in prior two-rate report; not an assertion about the particular2019hardware experiment.

Revised: original4kHz normal model, residualbeta/filter/limits/contact confirmation/preload/reference ramp/depth-rate/FFgates/diagnosticmu are inherited; `REVISED_QUERY_DELTA.diff` lists only local normal, actualp radius, local tangent basis and declared velocity lift. Coefficient.5 uses **measured tangential drag**, notmuhat*Fn_hat. Real sensor-confirmed loaded mode starts1.095s; full10Nreference3.095s. Force10+/- .5N continuous.5s starts2.69375s, confirmationEND3.19375s. Beta updates235621, mu updates232116; finalbeta=-.000006784745N, mu=.149870822. These estimates are not certified friction lower bounds. No tank/QP/Brake in this method.

WristFT uses existing supported-subtree inverse-dynamics/gravity compensation plus seeded Gaussian.01N/axis at4kHz; Fn_measured is measuredworldforce dot synchronized local outwardn, NOT simplyworldFz. Query uses only last already-availableFT; completedSTARTmeasurement is committed once, available atEND. TrueFn is for plant/safety/scoring only. Exact same-model qfrc_bias compensation is applied once; previous torque starts from initialbias as in the existing project, not a hardware zero-current power-up. Static known sphere, uniformfriction and no human disturbance are idealisations.

## Fixed-window force/speed results (no censoring by Fref)

|method/window|native n|true mean N|true RMSE vs10 N|FT mean N|FT RMSE vs10 N|along-circle mean mm/s|speed RMSE vs10 mm/s|
|---|---:|---:|---:|---:|---:|---:|---:|
|Amanhoud10-60|0|NA|NA|NA|NA|NA|NA|
|Revised10-60|200000|9.997705457|0.005078939|9.997701707|0.011194614|8.143333518|1.856676958|
|Amanhoud20-24|0|NA|NA|NA|NA|NA|NA|
|Revised20-24|16000|9.997778748|0.002427840|9.997655783|0.010270248|8.147857488|1.852147159|

Full all/air/loaded/steady/20-24statistics and counts are in NUMBERS_2.json. These are one simulation per method, not independent repeats of each time sample. Fixed[10,60)includes every actual sample. The short baseline has no steady population and cannot support a force/speed comparison at60s. Newloaded radius/axis statistics include startup, and native maxima include ENDsamples and the original failed endpoint, rather than selecting downsampled peaks.

Amanhoud slew-limited2279/2279accepted intervals, revised206/240000, amplitude-limited0both. Actual native slew ratios1+floating roundoff, same rate limits times250us. First terminal reason is true normal force>15N; torque, joint/workspace/collision guards are retained. Newcomplete trajectory passed all native checks. We do not claim that an END force guard prevented the observed baseline overshoot.

## Audit and export

Streaming hash/clock/geometry/KV/friction/FT/tank and revisednormal/FF/beta/mu checks passed. Actual-axis errors were recomputed from toolaxis/currentn. Bounded staticFK evaluations use isolated data and no integration; they are not extra cold trajectories. The final failedENDKV force was recomputed as15.194296796N. The initial/noise identity check covers both60sbanks and the old24sprefix. Original source/manifests listed in PRESERVATION.json are unchanged; no old raw evidence was written or copied.

One initial readout CLI invocation omitted requiredargs and exited before analysis; FIRST_READOUT_FAILURE.txt is retained. It was corrected without changing/re-running physics. A later documentation helper omitted its rt import; FINALIZATION_FIRST_FAILURE.txt retains that error; only the helper import was corrected. No simulation implementation bug was fixed after launch. The successful auditor's command is:
```
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_readout --out <closed-output> --docs <fresh-existing-analysis-directory>
```

Runtime reproduction from this C worktree, fresh output only:
```
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_wiping --config configs/sphere_wiping_20261203.json --out <fresh-absolute-output>
```

Actual output `results/track-compliance/outputs/sphere_wiping_20261203/attempt01/{amanhoud_200_500,revised50_4000}` contains native lossless compressed chunks/manifest, per-method resolvedCONFIG, INITIAL, summary, and firstfailure orFINAL. Parent COMMON_INITIAL/CONFIG/SOURCE/STATUS and owned docsLAUNCH_RECEIPT/console preserve exact command/PID/start/exit. ChildPID3793, startThuDec3 17:01:02 2026, parentexit0means evidence closed, not both methods passed. Total integrated242280 intervals, accepted242279. Two cold physics runs, commonIKstaticmodel1; auditor/static diagnostics do not integrate any physics. No other sessions contacted.

Ten focused unique pure geometry/reference/field/progress tests passed; final repeat followed only resolved-rate/tank metadata and causalFT logging changes before source freeze. No old test suite or simulation was repeated.

Exports are separate CSV payloads, no interpolation, no new figure/video/zip:
- Amanhoud_TRACE0p1:6rows0..0.5s, compressed252bytes SHA b33ff9ce0f862023e031c7d046d07221f8fcaa3ac7ff78f5b8c77e2ecead14e5. All0.1s samples precede its actual touch; native impact0.57s is separately in NATIVE_PEAK_WITNESSES.json and SPHEREROW. Do NOT extend its0-force trace to60s or simulate a missing impact curve.
- Revised_TRACE0p1:601rows0..60s, compressed17636bytes SHA 2f2fd3cb434ecee67073f0b1b893d540d29a544c33f539a450d9146a4b97479c. SPX0000..0022 were printed in four bounded tool commands.

Both CSVs have t_s,mode,contact,contact_x_mm,contact_y_mm,Fn_true_N,speed_mm_s,ori_err_deg. XYrelativeC is actualp for mechanicalcontact, sphereprojection forair (contact0); speed is raw contact-locus Bvx projected alongazimuth, actual materialslip is separately recorded. No air segment enters reported loaded progress. Mode1approach/preload,2revisedramp,3full-reference; mode0far only if applicable. The final60srow is the directly captured actualENDstate, not a fictitious next step. SPHEREROWone per method and SPHASH/SPXfull bytes were emitted to durable tool stdout. Circle completion remainsfalse; no extra orbit was run.
