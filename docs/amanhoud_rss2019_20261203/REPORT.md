# Amanhoud RSS2019 task-matched baseline: three actual cold runs, all stopped by hard force protection

This is a new C-owned experiment. It does not replace any previous baseline or the nine revised-DS trajectories. One independent cold run per stiffness, no retries. Runtime source commit **959ad121055107bf3f42ab65484433d4e13e28c9**. This is a task-matched KUKA/MuJoCo implementation, not reproduction of the original LWR hardware, sensing, orientation or nonlinear surface.

## Source and controller

Author paper: https://khoramshahi.github.io/_files/2019-RSS-motionForce.pdf (10-page version, Appendix D-A spans pp8-9). Local original PDF SHA256 63f35094bed150e7d8192ba11fec725be426a9b187c7b8fc44398c7ac057ced1. Eq33 states constant-norm rotated normal but does not uniquely specify R. Author public implementation https://github.com/epfl-lasa/ds_based_contact_tasks at **9f7c58099e7d854ee387ea0f9c2423d6ee238f78**, SurfacePolishing.cpp SHA256 638f1f170093544a4bb1d472a93c4e978e4e623b5f23bcadfd83773b53147bfd, is retained unmodified with license.

Public source mappings: normal toward surface and Gamma438-440 clamped0; polishingDS451-470; Rodrigues and normalization511-574; force switch474-508,578-592; optional force-error integral596-617; tank623-738; extra FT EMA953-984; initial s=60J constructor65-66; surfacePolishing_params.cfg EMA default.9 and post-modulation velocity cap.5m/s. The paper does NOT specify every code option or tank initial energy. We use paper Eq34 rather than optional integral or extra EMA. Author distance condition is `<.05`; paper `<=.05` is used. Startup mean0 until ten real available200Hz samples is explicitly recorded, not asserted to be paper-specified.

n=(0,0,-1) points inward. Gamma=max(actual signed gap,0). Let er be radial unit, et=+z cross er, u=normalize(-(r-R)er+r*pi*et). The circular direction, including radial coefficient1 and omega pi, follows public polishingDS and is normalized BEFORE rotation. Rodrigues rotates n toward u by theta=acos(n dot u)*(1-tanh(10 Gamma)); when paper contact branch is active, theta is the full angle. f=.010*R*n. No old contact_gated, c79 depth spring or revised-normal law is invoked.

Fd=0 for Gamma>.05; otherwise3N for MuF<3,10N for MuF>=3. MuF uses the last ten real wrist-task normal FT values published at200Hz, NOT ten4kHz samples. No force-error integrator, beta estimator, hysteresis, ramp, debounce, tangent FF or true-force contact gate. Desired velocity vd=f+(Fd/150)n; Fc=150(vd-v). Initial Fd=3N and Fc_z=-3.187582431448262N (Eq33 adds its small inward geometric component). All three actual cold gaps are .007999161448663583m.

Native plant is4kHz; entire raw nominal joint torque is computed at200Hz and held for20native intervals. The real actuator amplitude and slew limiter remains4kHz with **rates Nm/s times .00025s**, NOT times .005s. This is explicit whole-torque ZOH, including shared fixed2Hz orientation, projected posture and bias compensation; it is not a higher-rate DS-impedance torque servo. The shared fixed orientation/exact torque-null posture differs from the paper's kappa5 orientation profile. F/T remains the existing exact inertial/gravity-compensated wrist sensor plus seeded Gaussian .01N/axis; the window decimates previous available native samples at200Hz, without an extra20-sample average.

Original single-tank Eq23-28 is implemented: all f nonconservative, fc=0, cap60J, delta6J; s0=60J is the public-code initialization, disclosed as choice rather than paper fact. Explicit Euler update at200Hz and public-code clipping are logged. During these short actual prefixes s>59.9659J, all beta-prime corrections=1; recharge alpha near0 at the upper boundary is recorded. There is no dual-account QP or Brake. This sampled translational account plus shared orientation/nullspace and clipped/ZOH actuation does NOT certify full-arm passivity.

## Common conditions and comparability

Same cold q/qdot0, IK target, physical geometry,80mm radius, nominal10mm/s, plant mu.15/tanh regularization2mm/s, noise seed3122026 and the actual shared24s96,000-sample noise bank, wrist model, exact projected posture, normal15N hard stop, joint/workspace/torque/slew limits as prior nine cells. REFERENCE_COMPARABILITY.json verifies all nine initial and noise identities and pins their existing source artifacts; no old run was rerun or re-scored. Explicit KV plant is k=26600/38000/49400N/m,c=40Ns/m; native tip/table contact is disabled so there is no duplicate reaction. No human forces, static plane. Controller reads geometry and measured wrist force; Fn_true is evaluation/safety only.

Task changes from author: R80mm vs50mm, v0=.010 vs.25m/s, constant10N target vs10/15/20N changes; planar explicitKV vs learned nonlinear surface; existing robot rather than original LWR. Revised-DS comparison also differs in damping400 vs150,4kHz vs200Hz controller, normalized radial field vs kappa6 non-normalized field, normal law, orientation-contact permission and single tank. This cannot be interpreted as isolating one factor or as a failure of the original paper.

## Actual results

|k N/m|touch s|observed terminal END s|peak including first violating END N|accepted / integrated intervals|steady20-24s|
|---:|---:|---:|---:|---:|---|
|26600|0.19475|0.19600|15.820158131|783/784|NA|
|38000|0.19475|0.19575|16.880056357|782/783|NA|
|49400|0.19475|0.19550|16.711254432|781/782|NA|

All3 statuses are **FAILED**, reason actual normal force exceeded15N. This is an observed physical violation, not an all-limits-PASS trajectory. Parent process exit0 means the runner closed evidence, NOT successful physics. Forty decisions per case (120 total) have zero independent Eq34 audit mismatches. Each stayed entirely in3N branch; first3->10 is null, rises0, fallbacks0. MuF at last decision is below1N even though instantaneous impact force has risen. TenN +/- .5N continuously .5s was never achieved; all20-24s force/measurement/speed statistics null with explicit early-stop reason and n=0. Do not substitute the shorter prefix statistics for steady scores.

Loaded accepted samples:4/783,3/782,2/781, respectively (.001,.00075,.0005s). These do not establish sustained wiping. Prefix all-sample signed-speed means/RMSE against actual reference are in NUMBERS_3.json; even the contact-only2-4samples are diagnostic, not steady performance or independent replicates. Before touch the logs already show velocity oscillation and repeated torque amplitude/slew limiting. The whole-torque200Hz ZOH implementation and retained physical safeguards did not yield a valid24s baseline under this robot. A causal attribution to a single mechanism has not been established by a rate/controller counterfactual; none was run or tuned.

Amplitude-limited accepted native intervals203/202/201; slew-limited713/712/711. Actual executed slew ratio max1.0000000000000024 (floating roundoff); no relaxed rates. Solver warnings0; no QP/Brake calls. Tank output correction0; minimum59.965926980/59.965926986/59.965926992J. The account was not the stopping cause. FIRST_FAILURE retains the original END witness and failing native tick separate from integrated count; the failing interval is not silently inserted into the accepted native chunk.

## Evidence and reproduction

- CONFIG.json, SOURCE.json and REFERENCE_COMPARABILITY.json in actual output parent.
- Each minus30/matched/plus30 has INITIAL.json, SCENARIO.json, summary.json, FIRST_FAILURE.json, canonical native/manifest.json and lossless native/chunk_000000.npz. There is intentionally no successful FINAL.json.
- CLOSED_AUDIT.json: exact chunk bytes/hash, native time/order/noise/KV, independent Eq34/closed-form rotation/force/tank recursion, held raw torque, actual delivered torque and true-time slew checks.
- NUMBERS_3.json / SUMMARY_3.csv and DIAGNOSTIC_PREFIX.json contain complete machine-readable numbers and missing-window reasons.
- MATCHED_TRACE_PREFIX.csv:40 data rows0..0.195s on exact ticks0,20,..780; not extrapolated to9s. Its zlib bytes are exported with AMHASH/AMX; the three JSON records with AMANROW were printed to tool stdout.
- TEST_FIRST.log / TEST_RESULT.json:8 pure adapter tests passed; no model construction/integration during tests. No historical suites were rerun.
- LAUNCH_RECEIPT.json and console.log retain exact command, PID/start, observed exit and failures. Prior results and default sources were not edited.

From C worktree, using a **fresh** output path (do not overwrite/retry archived attempt01):
```
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.amanhoud_rss2019 --config configs/amanhoud_rss2019_20261203.json --out <fresh-absolute-output>
```
The closed readout command is in CLOSURE.json. No additional simulations, tuning, plot generation or comparison reruns were performed after these3 independent attempts.
