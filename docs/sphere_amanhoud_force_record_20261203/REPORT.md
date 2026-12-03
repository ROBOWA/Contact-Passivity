# Amanhoud sphere: force-observation tracking diagnostic

Exactly one new cold trajectory completed 60 s / 240000 native intervals, PID4924, OSexit0; wall74.046284s. Run source e122fc07634e838830e88e78ed7cb13f16cb05d0; frozen controller/geometry dd108f67351543644059942179aefcd79c450f6f. All protected sphere functions/classes except the run wrapper are AST-identical to frozen source. No geometry, controller, orientation, plant force, FT, tank, limits, clocks or noise tuning. The original failed trajectory and prior revised60s raw evidence remain in their original paths.

The ONLY acceptance change is explicit normal_force_record_only=True on the native START/END physical check. The original 15N threshold remains in config and negative force margin remains logged. Force is not clipped. All other finite-state/joint/workspace/collision/actuator/torque slew/solver/storage/wall/step checks are retained. Default remains False; 7 pure guard tests pass. This diagnostic is NOT a pass of the original15N force criterion. No generic force-rejecting postchecker was invoked; the new readout streams actual closed logs without constructing models or integrating physics.

Same cold IK/seed/common state and complete60s noise bank were exactly equal to the original run. Every one of75fields across original2279accepted rows is exact; the original failed interval's q/v, command/raw/actual torque, full END q/v and END normal/gap/force match exactly, including Fn15.194296796111894N at0.570s. See PREFIX_EXACT and PREFIX_END_EXACT.

First mechanical loaded contact0.5665s; loss0.60325s (KV force first reaches0 while still37.769um compressed); actual positive geometric gap0.60425..0.64275s,155native samples38.75ms; recontact0.643s then continuous loaded contact through60s. Contact predicate is gap<0 AND trueFn>0, independent of the paper mode flag. Loaded START fraction98.989583333%; both-END loaded duration59.3935s; longest uninterrupted contact59.357s. No air/gap interval is included in net loaded sweep.

FT outer gates3->10 at0.575s (muF4.222498798N),10->3 at0.640s (2.148844293N),3->10 at0.655s (3.701210219N). These use ten published200Hz local-normal FT samples, not plant truth. Peak true force35.350963753N at0.5815s. Two >15N episodes: native interval envelopes[0.56975,0.59525) and[0.65075,0.66675),166intervals=41.5ms using either endpoint>15; START-only164samples=41.0ms. First actual sampled exceedance is END0.570s. These are sampled intervals, not interpolated continuous crossings.

True force9.5..10.5N sustained band enters0.7915s;2000native STARTsamples confirm at END1.2915s, with no later exit through60s. First and last qualifying recovery are this same interval. Mechanical loaded tracking interval after rebound is0.643..60s; this is not a claim that speed/radius targets were met.

Actual loaded net sweep91.002496049deg=0.252784711laps, no360degree completion; target-circle progress127.063454686mm, actual variable-radius signed horizontal arc129.148743356mm. Nominal target arc600mm in60s, target circumference502.654824574mm. Loaded radial errorRMS1.309310628mm/maxabs6.364974675mm; fixed[10,60)RMS1.250641623mm/maxabs1.504090233mm.

Fixed common[10,60),all200000native samples: trueFn mean9.999878045N,RMSEvs10N0.000162827700N;FT mean9.999876638N,RMSE0.009986495305N. Signed along-circle contact-locus speedmean2.152614483mm/s,RMSEvs10mm/s7.847385988mm/s; actual tool+z vs current inward-normal error mean0.012396545deg,RMS0.012468147deg,max0.014558153deg. This baseline attains force but tracks the requested tangential speed poorly. No favorable speed claim is inferred from successful integration.

Torque amplitude clipping0; actual slew-limited2791intervals, max normalized slew1.0000000000000142 (original tolerance1e-8). Tankminimum59.771665459J, actual output interventions0,60Jinitial; original single tank active, no dual-account QP/Brake. Geometry1m sphere,80mm contact circle,10mm/s reference,38000N/m+40Ns/m KV,mu.15; unchanged noise sigma.01N/axis. Identical minimal SLERP reference, finite2Hz angular servo; actual Amanhoud outer200Hz and inner500Hz. Project-native plant/guards4kHz; no assertion of exact2019robot replication.

Prior revised50reference is reused only by hashed artifacts in REUSED_REVISED_REFERENCE.json: no new revised trajectory/audit. It completed60s, peak10.002513179N, net344.371180883deg, steady speed8.143333518mm/s; its original source/config remain separately bound.

Raw path: /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_amanhoud_force_record_20261203/attempt01/amanhoud_200_500. Lossless75-column native chunks+manifest, CONFIG/INITIAL/FINAL/summary retained; no duplicate raw trees. METRICS.json and RAW_INDEX.json bind closed analysis.

Plot CSV has1777unique real rows: complete duration every0.05s UNION0..1.2s every0.002s, plus actual terminalEND; no interpolation. Columns t_s,contact,x_mm,y_mm,Fn_N,vt_mm_s,ori_deg,Fd_N,loaded_segment_id. Loaded coordinates are p=x-.009n, air uses surface projection; xy relative(.55,0)inmm. vt is actual contact-locus derivative along azimuth, not material slip. Segments1/2 identify separate contact episodes; air0. Fd is held commanded outer force target, not reaction or full damped force. Terminal Fd is last actually applied command. CSV/zlib SHA+bytes are in METRICS; RGHASH/RGX0000..0063 emitted in six independent commands (12blocks each except last4), no truncation observed.

Reproduction (fresh --out required, never overwrite this output):
```
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_force_diagnostic --out <FRESH_OUTPUT> --reference /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_wiping_20261203/attempt01
```
Closed analysis:
```
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.sphere_force_readout --out /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/sphere_amanhoud_force_record_20261203/attempt01 --docs <FRESH_ANALYSIS_DIR>
```

No method or hard-limit changes beyond the explicitly user-authorized normal-force observation. No unrecorded failed attempts; one physics trajectory, no retries. The different sphere/adapted orientation/clock/damping/friction compensation conditions do not permit a unique causal attribution of the original early stop to sphere alone.
