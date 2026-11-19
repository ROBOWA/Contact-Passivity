# Stage11 proximal versus legacy point / 同条件物质点比较

This is a **component comparison**, not the continuous mission or a proof that proximal placement is uniformly superior. Both native two-second fixtures complete Track with all applied constraints valid; neither uses a raw guard/fallback. All comparisons below use each run's **own SAME-link no-human shadow**, exact native timestamps and the archived identical `native_model.mjb`. No interpolation, smoothing or simulation is used by the readout.

The physical/controller/bank initial NPZ arrays are byte-identical across the two actual cases. Both explicitly admit 3 J gravity-settled available E and 8 mJ H at the archived actual state t=56.879 s, with fresh identical supervisor/dwell/continuation initialization. Controller laws, limits, gravity settlement and task are the same. Contact location is the intended treatment. A changed material point is not asserted to be the same complete augmented human-input state.

## Held settings and realized loading

The scheduled input interval is 57.181–57.981 s (0.800 s), ramp/hold/release 0.2/0.4/0.2 s. Both use K=200 N/m, D=3 N·s/m, 20 mm initial anchor offset along fixed world direction
`(-0.39059879268038855, 0.8507252735450218, 0.35170881721726993)`
and a linear anchor following that point's **own measured initial velocity** with factor 1. The proximal factory forms this direction using its null-space/inward direction plus opposition fraction 0.5; the legacy comparison supplies the resulting world vector directly with no second opposition term.

At installation, the full 6D TCP task Jacobian has rank 6 and one Euclidean joint-velocity null direction. `||JH N||` is 0.0922674 m/rad at link4 versus 0.0276131 m/rad at link5 (3.34×). This is instantaneous kinematic leverage, not a controller-gain or finite-motion guarantee; it does not imply larger realized displacement under differently coupled feedback.

These are the same gain/window/world-offset/following-rule settings, **not identical realized force or anchor velocity**. Different point kinematics cause different forces and work. Initial anchor world velocities are:

- link4: `[0.007047371621279762, 0.0009244266144685612, -0.0016529929798968076]` m/s.
- link5: `[0.009460873245906576, -0.011942273000514864, -0.0012317549341998842]` m/s.

The new link4 point is the exposed orange-mesh triangle centroid with local coordinates `(0.00356633337,0.03666033185,0.11215833317) m`; its 10 mm outward visibility ray hits that exact mesh face. The visual shell lies 6.583 mm inside the native conservative collision envelope, and the initial point-to-table-box distance is 0.5983 m. The legacy link5 point is `(0,.04,.12) m`. **No new physical surface/normal audit is asserted for link5**, and its declared reference-normal projection must not be interpreted as inward/pulling contact classification.

| Actual case | Whole active pulse force peak / RMS [N] | Applied QP+Track [ms] | QP+progress+point norm≥3mm [ms] | QP+progress+positive push projection≥3mm [ms] | Incoming-positive+QP+progress [ms] | Peak applied QP [Nm] |
|---|---:|---:|---:|---:|---:|---:|
| link4 selected proximal | 3.714744 / 2.694471 | 334.00 | 334.00 | 334.00 | 132.25 | 0.159209 |
| link5 legacy point | 3.639012 / 2.654572 | 717.00 | 463.75 | 443.25 | 0.00 | 0.541015 |

QP correction is measured from **native applied torque minus logged amplitude/slew-processed nominal torque**, excluding pending commands and non-Track modes; metadata discrepancy is exactly 0 Nm in both runs. Progress is true TCP Jacobian velocity projected on the saved actual reference tangent, greater than 20% of 20.943951 mm/s. The old link5 case has **larger and longer QP**, so the proximal result is not advertised as stronger QP intervention.

## Same-time comparison while both have meaningful QP

Use the **same actual 334 ms interval 57.562–57.896 s**, 1336 native samples per case. Both are Track with actual QP>0.01 Nm and positive task progress. Point differences compare the declared material point against its own same-point shadow, never link4 position against link5 position. Joint differences are comparable seven joint coordinates; TCP differences compare the same TCP against its matching shadow.

| Case | Matched point norm range [mm] | Max joint difference [deg] | Peak joint-difference norm [rad] | Peak matched TCP XY difference [mm] | True TCP tangent [mm/s] | Native Fn range / Fn−10 RMS [N] | Min H [mJ] |
|---|---:|---:|---:|---:|---|---|---:|
| link4 | 5.379–8.388 | 3.295 | 0.087983 | 0.416 | 21.010–21.984 | 9.369–10.148 / 0.531 | 6.947 |
| link5 | 4.471–9.841 | 13.050 | 0.348543 | 2.514 | 25.260–25.616 | 6.146–7.382 / 3.457 | 3.139 |

The link5 comparison produces at least as much matched material-point motion and much more joint motion; therefore **link4 is not uniformly better at producing visible deflection**. The selected link4 case instead preserves normal-force tracking and nominal tangent speed more closely, uses less joint excursion, retains more human headroom, and has 132.25 ms of measured human-to-robot positive power while QP and sliding coexist. In this common interval the signed robot-to-human work is 0.008390 mJ (link4) versus 2.443709 mJ (link5). Neither a force norm nor a gain alone explains the change.

All 1336 qualifying link4 force samples have `F_H dot outward_surface_normal<0`, consistent with an inward push on the audited surface; the spring–damper remains bilateral and is not artificially clipped. No incoming-positive QP overlap is observed for the legacy link5 case. Its active hard QP row includes `force_lower_N:0`, and Fn remains above the unchanged 6 N Track floor. Native safety protection is not exact 10 N tracking.

The selected proximal point satisfies the requested ≥100 ms / ≥3 mm simultaneous criterion in a matched component. The prior Stage10 0.803 mm result used a different 0.4 s / mostly radial input, so 8.388 mm versus 0.803 mm is **not a link-only ablation**. The continuous new mission must be independently measured; these component numbers are not relabeled as full-run counterfactual results.

## Sources and reproduction

- `results/stage11_gravity_proximal_20261119/fair_cross_link_comparison.json`: common-time numeric table, exact source paths/hashes and initial byte comparisons.
- `paired_link4_oblique4N_v2/{pair_summary.json,shadow_match.json,paired_control.csv}`.
- `paired_link5_matched_world/{pair_summary.json,shadow_match.json,paired_control.csv}`.
- Native actual folders: `probe_link4_oblique4N/`, `probe_link5_matched_world/`; corresponding no-human folders `shadow_link4/`, `shadow_link5/`.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.stage11_pair --actual results/stage11_gravity_proximal_20261119/probe_link5_matched_world --shadow results/stage11_gravity_proximal_20261119/shadow_link5 --out results/NEW_paired_link5
```

This report uses only saved data and native model kinematics. Finite script-specific outcomes do not establish arbitrary-user, unknown-model, continuous-time or hardware guarantees. No additional simulation was run to make this table.
