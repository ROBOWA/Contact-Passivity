# Corrected Amanhoud RSS2019 two-rate baseline: six completed independent cold runs

All six predeclared cases completed24s /96,000native intervals, one replicate per cell. No retry, retuning, added mode state or disabled guard. Runtime source commit **bcdd8345521803712138dd5cbfb62cdae553257b**. This supersedes the interpretation of archived attempt01 as an interface-matched baseline; its three torque-ZOH physical failures, code, reports and tests remain unchanged. PRESERVED_ATTEMPT01.json and closure verify29 protected files exactly unchanged.

## Source interface and scope

See SOURCE_INTERFACE.md and original downloaded files with SHA manifest. Author SurfacePolishing@9f7c580:172-183 and828-848 publishes velocity/angular velocity and quaternion, subscribes current pose/twist/FT and lower-controller D. It does not emit joint torque. Dependencies select kuka-lwr-ros dev_controllers. Pinned wrapper8e49229:Passive_ds::update:106-149 reads current measured twist, calls DSController, then maps current Cartesian wrench by J transpose at228-248. The historical dependency dev candidate58f7331:DSController::Update:69-85 is `-D*v+lambda0*vd`; with all eigenvalues150 this equals150(vd-v).

Public launch@8e49229 uses external single_lwr_robot/config/980241-FRI-Driver.init; public examples@42310d2 has CycleTime=.002s at15. Thus200Hz outer +500Hz inner is the **public launch default structure**, not a proven measurement of the exact paper experiment.4kHz inner is the present research-project task-matching choice; it is NOT claimed as original-hardware frequency.

The imported Policy/rotation/Eq34/tank functions are byte-unchanged from archived source959ad12. Paper Eq34 has Gamma<=.05; Fd3N below the strict measured-force mean threshold3N, else10N; no ramp, force-error integral, beta estimator, hysteresis, debounce, extra F/T EMA or friction FF. Gamma=max(signed physical gap,0); n=-worldZ; R uses the public normalized circular direction and Rodrigues rotation, theta=(1-tanh(10Gamma))*pi/2 unless Eq34 contact. Author radial coefficient1 and omega pi are retained; task radius is.080m and v0=.010m/s. These replace paper.050m/.250m/s and its changing10/15/20N target with the common10N task. The ten real force samples are200Hz, first complete window at.05s; native FT remains4kHz and the most recent already-available sample is decimated at outer decisions, never future data.

Single original tank Eq23-28 is updated once each5ms outer decision, cap/initial60J and transition6J, all f nonconservative, fc0. Initial60J is the public constructor choice, not explicitly fixed in the paper. No second tank/QP/Brake. Minimum energy remains>59.89J, zero beta-prime output interventions, zero upper/lower energy clipping. Alpha's near-cap recharge gating is recorded; it is distinct from suppressing the issued motion command. This sampled translation account does not certify whole-robot passivity under additional posture/orientation, sampling and actuator limiting.

## Actual loop and remaining implementation differences

Outer samples current position/twist and causal F/T, computes Eq33/Eq34/tank once per20native ticks; publishes held tank-modulated vd and a shared fixed quaternion. Inner torque uses **current actual twist, Jacobian, orientation and model**, Fc=150(vd_held-v_actual). The normal task point is9mm belowTCP along normal, so Jc^T n=Jtcp^T n for this geometry. `inner_Fc` is the force actually fed to torque(); `Fc` is retained outer diagnostic only and is NOT the held force used for actuation. Raw torque is recomputed every native step for4kHz or every8steps for500Hz. The native limiter still processes desired torque with actual250us elapsed time and native physical START/END checks. Delivered torque may ramp at4kHz under the slew limiter even when raw500Hz torque is held.

Outer and500Hz clocks have a10ms common period. A command arriving at an outer-only tick is first used by the next regular inner tick, never an extra torque update: wait0 or1ms. CLOCK_FIELD_CLARIFICATION.json defines the exported `max_inner_command_age_s` as the generation-timestamp lag (5ms at500Hz), NOT transport latency. Maximum actual setpoint age at native START is5.75ms (500Hz) or4.75ms (4kHz).

Orientation is intentionally the SAME benchmark fixed initial/table-normal quaternion and2Hz operational-inertia angular law as previous comparisons, with the same existing integral and bound. Its permission is only existing Eq34 mode/intervention, with no new contact logic. The same exact dynamically torque-null posture and same-model qfrc_bias once are retained. Their computation, including integrating orientation state over actual inner dt, moves to the inner loop together with torque. This is the interface correction, with no new controller gain or physical parameter. The author's wrapper instead exposes direct axis-angle rotational stiffness/damping/integral, optional twist smoothing (defaulttrue/.01), and optional Euclidean pseudoinverse joint-limit/home/velocity nullspace torque. We do not substitute its unspecified installed gains, smoothing or hardware gravity handling. Therefore even500Hz here is a public-default **frequency/structure comparison**, not an exact original robot/software reproduction. No failure is attributed to a single untested cause.

Shared conditions: identical actual cold q/qdot0, target, geometry, initial gap7.9991614487mm, noise bank/seed3122026, ideal inertial/gravity-corrected wrist FT + Gaussian.01N/axis, static plane, no human forces, fixed mu.15 with tanh slip regularization2mm/s. ExplicitKV k=26.6/38/49.4kN/m,c=40Ns/m is applied once at the real contact material point; native tool/table contact disabled. Same native torque/slew/joint/workspace/force15N guards. All nine existing revised-DS initial/noise/plant identities were checked by the runner; no old trajectories or suites rerun. RevisedDS differs in control law,d400,4kHz frequency and radial field, so those comparisons cannot isolate a single mechanism.

## Fixed20-24s results

Each score uses all16,000native samples in [20,24), without censoring by load, Fd, low slip or error. One simulation per cell; time samples are NOT independent replicates. Velocity is the signed projection onto the current normalized planar polishing direction. Its primary error is against the actually held desired velocity projected onto that same direction; the common10mm/s error is also retained. Actual projected reference mean is approximately9.99999997mm/s in all six steady windows.

|inner Hz|k N/m|true force mean N|true force RMSE N|FT mean N|FT RMSE N|signed speed mm/s|speed error RMSE mm/s|
|---:|---:|---:|---:|---:|---:|---:|---:|
|4000|26600|10.000135364|0.000135372340|10.000024740|0.009963819064|2.127819227|7.872180745|
|4000|38000|10.000135378|0.000135387172|10.000024754|0.009963819136|2.127819229|7.872180744|
|4000|49400|10.000135400|0.000135408740|10.000024776|0.009963819219|2.127819229|7.872180744|
|500|26600|10.000015704|0.000017439001|9.999905080|0.009964206253|2.127676542|7.872323431|
|500|38000|10.000015735|0.000017465892|9.999905111|0.009964206129|2.127676460|7.872323512|
|500|49400|10.000015813|0.000017535621|9.999905188|0.009964205553|2.127676292|7.872323681|

All steady true and measured10+/- .5N band fractions100%, steady loaded fraction100%. Actual signed speed is about2.128mm/s rather than the requested10mm/s: a real task-tracking deficit retained without tuning. Very small true force error is an idealized constant-force equilibrium result with exact same-model compensation/static plane; the actual FT noise RMSE is about.009964N. It is not evidence of sub-mN physical measurement accuracy. Friction and no tangent FF are present.

|inner Hz|k N/m|physical touch s|3->10 s|band entry / confirmation END s|cold peak N @s|slew-limited native|tank min J|
|---:|---:|---:|---:|---|---|---:|---:|
|4000|26600|0.43725|0.46500|0.53825 / 1.03825|11.076850871 @0.51675|11|59.892209663|
|4000|38000|0.43725|0.46000|0.51875 / 1.01875|10.536460733 @0.51225|12|59.893016082|
|4000|49400|0.43725|0.45500|0.47725 / 0.97725|11.529533940 @0.45900|12|59.893375312|
|500|26600|0.43625|0.46000|0.52400 / 1.02400|11.284943554 @0.50075|250|59.892122947|
|500|38000|0.43625|0.46000|0.52650 / 1.02650|10.758455323 @0.51275|251|59.893008869|
|500|49400|0.43625|0.45500|0.52500 / 1.02500|11.348638036 @0.45450|241|59.893374205|

Each case has one3->10 switch, zero fallback, one actual contact entry and zero contact exits. InitialFd3N, initial inward force command3.187582431N (3N plus small Eq33 approach component), initial inward vd21.250549543mm/s; initial tangential vd9.921498162mm/s. Before switching Fd=3, afterward10 for the remainder; exact phase dwell is in NUMBERS_6.json. Whole-record load fractions .98178125 (4k) and .9818229167 (500). Whole/loaded-record band fractions are separately present, rather than calling startup samples settled.

No amplitude-limit intervals, hard physical/integrity violation or solver warnings; no failed/aborted tails in these new six. Startup/switch slew limiting remains active and counted; maximum executed slew ratio1.0000000000000024 is floating roundoff, not a changed bound. All28,800outer decisions independently match Eq34 and closed-form rotation/tank recurrence. Outer commands are exactly held for20steps; raw torques change95,999times per4k run and11,999times per500Hz run, with96,000/12,000inner updates respectively. Every raw torque equals logged bias+task+orientation+posture; actual torque is independently reconstructed from per-native amplitude/slew clipping. Noise bank andKV reconstruction are exact. Sensor-force provenance guard and current source pins pass.

## Artifacts and commands

Runtime entry `kuka_table_sim/amanhoud_two_rate.py`; shared unmodified outer functions `kuka_table_sim/amanhoud_rss2019.py`; closed-only auditor `kuka_table_sim/amanhoud_two_rate_readout.py`. Configs `configs/amanhoud_two_rate_4000_20261203.json` and `_500_20261203.json` differ only inner rate/dt. Six small pure scheduler/interface tests passed, no model/native calls during tests; previous eight outer tests are unchanged and were not rerun.

Actual directories:
- results/track-compliance/outputs/amanhoud_two_rate_20261203/inner4000_attempt01/{minus30,matched,plus30}
- results/track-compliance/outputs/amanhoud_two_rate_20261203/inner500_attempt01/{minus30,matched,plus30}
Each includes canonical24lossless native chunks, native manifest, INITIAL/FINAL/SCENARIO, summary and METRICS. CONFIG/SOURCE/REFERENCE_COMPARABILITY/STATUS in campaign parents; command, PID/start, observedOSexit and console in LAUNCH_4000/500.json and console_4000/500.log. Both parent exit0 and all six native completion statuses independently COMPLETE.

`main4k/NUMBERS_3.json`, `aux500/NUMBERS_3.json`, combinedNUMBERS_6.json and SUMMARY_6.csv contain exact scores. CLOSED_AUDIT.json in each analysis directory binds hash/clock/causality/force/tank/hold/limit checks. SOURCE_INTERFACE.md retains exact original source/line mapping and frequency qualifications. CLOSURE/FINAL_MANIFEST bind provenance and all paths/hashes without duplicating native files into Git.

Both matched traces contain exactly1,801data rows,0..9s inclusive, ticks0,20,...36000, no interpolation/smoothing. Columns t_s,Fn_true_N,Fd_N. main4k/MATCHED_TRACE_PREFIX.csv.zlib SHA194b46f5071f6ea7d7cf3c0672c1e6d5df1e2483fb6b2add27bd16f2b7f3834a,7412bytes; aux500 corresponding SHA44dbaf42e0c8486e39a874b764183c3065531f9183b4f6868b9593ca2ca28077,9232bytes. Exact bytes were exported with AMHASH/AMX tags trace and500; mainAMANROW and auxAMANAUX records were printed to durable tool stdout. No new paper figure was generated.

Reproduce from this C worktree to a FRESH output path, once per selected rate (never overwrite archived directories):
```
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.amanhoud_two_rate --config configs/amanhoud_two_rate_4000_20261203.json --out <fresh-absolute-4k-output>
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.amanhoud_two_rate --config configs/amanhoud_two_rate_500_20261203.json --out <fresh-absolute-500-output>
```
Readout uses `python -B -m kuka_table_sim.amanhoud_two_rate_readout --out <closed-output> --docs <fresh-existing-analysis-directory>` with the same thread environment. No new physics is invoked by it. No other sessions were contacted.
