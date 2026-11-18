# Enlarged circle reference and native lap

This is an opt-in reference/initialization change. The legacy default remains `CircleConfig(radius_m=.020, period_s=6)`. `stage8_circle.enlarged_circle(1.25)` uses radius **25 mm**, diameter **50 mm**, period **7.5 s**. Both prescribe **20.943951 mm/s** after phase entry. The original XY centre is retained at **(528.606353 mm, 0)**.

`CenteredCircularForceController` moves the reference entry origin +5 mm in world x with a two-second rest-to-rest quintic during the above-table initial approach. It starts at the actual initial TCP reference with zero velocity and acceleration and ends with zero added velocity/acceleration. No q, velocity or time is assigned after the ordinary initial home reset. Existing operational-space/force control, native dynamics, amplitude limits and the original joint slew limits produce all motion. The temporary warmup slew adapter is removed at the demonstration snapshot; the continuous runner applies the same torque path thereafter. Recovery receives the shifted final `x_ref`, so its circle has the same centre too.

`prepare_enlarged_entry()` independently reproduces legacy warmup to measure the old phase and independently runs the enlarged controlled startup. It does not copy legacy physical state. Old initial time is 12 s; the enlarged sample is **12.698 s**, last computed phase **2.925451079 rad**, against old **2.925869958 rad** (−0.000418879 rad, half a fast tick). `phase_aligned_offset()` maps each old onset phase using the measured phases and angular rates. Old relative onsets 12/12.8/13.6 s map to **15.0005/16.0005/17.0005 s**, retaining individual force amplitudes, ramp, hold and release durations. This is a reference-phase mapping; it does not assert identical physical joint trajectories.

Canonical standalone reproduction:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage8_circle \
  --out results/stage8_recovery_circle_20261118/lap-NEW \
  --scale 1.25 \
  --old-run results/stage7_conformance_20261118/continuous_guard_ordered
/Users/carl/code/contactPassivity/.venv/bin/python -m pytest -q tests/test_stage8_circle.py
```

The authoritative native lap is `results/stage8_recovery_circle_20261118/lap_enlarged_1p25_complete_footprint/`. All 16 checks pass over one 7.5 s lap (30,000 actual native substeps, 0.25 ms). Measured XY diameters are **52.6101/51.7976 mm**; path RMS **1.1775 mm**; mean actual tangential speed **21.8835 mm/s** and speed RMS error **0.94768 mm/s**. Normal force is **9.69756–10.30484 N**, RMS reference error **0.0030504 N**. The independent contact predictor uses solref time scale 1.05; the actual plant/contact parameters are unchanged.

Finite footprint checking uses the actual table box frame and all four physical tool collision geoms, plus both tool visual meshes. Sphere/cylinder/capsule projections use their exact support in each of the four table edge halfplanes. Mesh support uses compiled native vertices reduced to their convex hull; linear support extrema are unchanged by that reduction. The minimum whole-tool signed edge margin is **114.923 mm** (positive), over every native evaluation. This checks the entire projected tool, not just TCP centre or a bounding box of the path. Original table geometry is unchanged. Joint positions/speeds, Cartesian workspace/speed, amplitude, control-tick slew, 6–15 N force bounds and absence of unexpected contacts all pass. Peak torque utilization is **14.8218%**, and maximum per-joint control-tick slew is **2.24872 Nm/s**, below the original 150–300 Nm/s limits.

The separate controlled warmup has no unexpected contacts, force peak **10.30392 N**, tool speed peak **49.9766 mm/s**, and whole-tool minimum edge margin **115.468 mm**. It respects original amplitude/slew; some approach ticks reach the original 300/250 Nm/s limits. Native warmup samples are retained in `controlled_warmup_native.npz`.

The lap account has Ec initially 20 J, Emin=1 J, no upper controller cap, BH=.05 J and zero dissipation credits. Actual actuator work is **0.279952403 J**, net cycle bE slope **−0.037326987 J/s**, BH remains exactly .05 J, and ledger closure is **1.71e−13 J**. No lower clipping/reset occurs. Earlier `lap_enlarged_1p25` and `lap_enlarged_1p25_uncapped` pilots are preserved: the first deliberately inherited a 20 J upper spill cap, so its −0.229855 J/s capped balance slope includes lost gravity recharge and must not be reported as physical net cycle work. The authoritative uncapped run has zero upper spill.

`old_new_xy.png` uses exactly the same physical millimetre axes. Old actual positions are kinematics evaluated from archived Stage 7 native q over 12–18 s (no dynamics rerun); their XY diameters are **43.6010/42.4915 mm**. New positions are the actual independent enlarged lap. Its JSON records the exact archived source hash. This nominal lap is finite simulation evidence, not an integrated supervisor pass or a uniform clearance/passivity theorem.

## Second bounded enlarged candidate: 22.5 mm

The +25% circle passed nominal geometry and lap checks. Its first integrated attempt did not exhibit the requested ordinary H-guard sequence because the selected 80 ms common Brake proposal at 29.838 s failed its stopped-terminal check at 29.929 s: maximum joint speed **0.048161449 rad/s > 0.03 rad/s**. An existing verified fallback remained available. This was a full-sequence continuation check failure, not a nominal geometry or table-clearance failure. This does not show that no physically feasible policy exists. The second bounded geometry is **radius 22.5 mm (+12.5%)**, period **6.75 s**, same centre and prescribed linear speed. It uses the same source and constraints, with a **2.5 mm C² controlled entry shift**; no additional behavior change. Integrated acceptance is reported separately.

The native one-lap candidate at `results/stage8_recovery_circle_20261118/lap_enlarged_1p125_complete_footprint/` passes all 16 checks. Actual XY diameters **48.0626/47.1106 mm**; path RMS **1.35204 mm**; mean actual speed **22.1680 mm/s**; normal force **9.70022–10.30271 N**, RMS error **0.00310362 N**; full collision+visual tool footprint minimum table-edge margin **117.2473 mm**. Actual actuator work is **0.259227630 J**, uncapped raw cycle controller slope **−0.038404093 J/s**, BH exactly .05 J, closure **1.67e−13 J**. Startup is naturally controlled to **12.349 s**, phase discrepancy **−0.000232711 rad**; equivalent old onset offsets map to **13.50025/14.40025/15.30025 s** without changing individual push amplitude or duration.

Reproduce with the standalone command above using `--scale 1.125` and a fresh output path. Its own `old_new_xy.png/json` and `circle_candidate_1p125_evidence.json` retain paths and hashes.
