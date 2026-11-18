# Stage 5 boundary visualizations

Scope: read-only postprocessing of saved deterministic cases. No native case,
sweep, controller, or integration is executed by the visualization code.
The adapter now reads the actual screen CSV and independent applied case
summaries/ticks. Executable and test sources are frozen after three focused
visual tests passed; no cases were rerun for these artifacts.

## Evidence classes and tested grid

Screening and applied results must occupy distinct panels and use explicit
legends. A successful candidate screen is not an applied trajectory or a
closed-loop acceptance. Missing cells remain untested/unknown; failed,
infeasible, rejected, timeout and halted cases remain distinguishable.
The body-fixed point, direction, phase, amplitude, units, input type and tested
horizon remain visible. Different amplitude units are never pooled. Plots
describe only the actual discrete tested grid, not a uniform contact envelope,
continuous invariance or arbitrary human interaction.

Canonical fields preserved by the actual-schema adapter:

```
case_id, evidence_kind: screen|applied,
contact_id, body, local_m, direction_id, direction_world,
phase_rad, amplitude, amplitude_unit, input_kind,
outcome, first_failure: {stage,time_s,row,margin,reason},
metrics: {min_bE_J,min_BH_J,max_positive_Yield_pH_W,
          positive_Yield_work_J,ledger_error_J,
          reserve_error_E_J,reserve_error_H_J},
artifact_dir
```

Measured minima, signed/gross positive human work, ledger residuals and reserve
errors are distinct quantities with units. A missing metric is not zero. A
failure label should retain its first failing row and time instead of being
reduced to a single generic unsafe label. Report any declared tolerance
alongside the measured metric; do not infer a proof from a finite grid.

## Saved applied-case native playback

Existing API:

```
from kuka_table_sim.continuous_demo_visuals import render_video
render_video(case_dir, output_mp4, fps=20, backend="native")
```

The case directory provides `physical_log.npz`, `ticks.json`, and preferably
`summary.json`/`config.json`. The native renderer uses the existing KUKA assets
and actual saved seven-joint poses through `mj_kinematics` only. It does not
step physics or call a controller. Human markers use saved world
`human_point`/`human_force`, so the application body/point may vary without a
standard-link assumption. Each movie must retain the actual case ID and source
hashes; all original cases remain unchanged.

Required physical fields are actual `q`, `t`, `task_force`, `E_c`, `b_E`, `B_H`;
the dual-ledger observer also supplies the time-aligned start ledgers, human
point/force/power, actual torque and `t_end`. Tick fields carry mode, applied
QP-derived deviation, pending-command status and raw/bounded thresholds.
Absent references/metrics remain visibly unavailable. A changed geometry model
requires an explicit corresponding asset configuration rather than silently
assuming this standard iiwa scene.

Playback uses recorded left samples, no pose interpolation. Slow playback is
explicitly labeled with its simulation-seconds/video-second rate. Any omitted
intervals require the segmented-digest flag and label. Partial/failed prefixes
retain their status. Source timestamps, hashes and full decode counts are
recorded. Local decoded-frame QA is separate from external delivery or final
acceptance.

Display conventions inherited from the tested renderer are equal physical XY
scale; planar reference circle at actual TCP height (not a normal position
target); fixed force-arrow scale 0.30 m/N with 0.18 m cap and no minimum length;
and a 0.06 m display leader offset linked to the actual known human point.

## Frozen actual outputs

`results/stage5_boundaries_20261118/visuals/` contains `screening_grid.png`,
`applied_results.png`, `applied_coverage.csv`, normalized `summary.json`, one
`representative_direct_wrench.mp4`, its decoded-frame QA, and `provenance.json`.
The provenance file fingerprints all 24 original applied summaries and the
screen CSV, plus plotting/test/renderer sources. Raw case artifacts remain
unchanged in their original directories.

Actual counts are 62 screen rows, 56 completed open prefixes and 40 feasible
hypothetical common backups; these are separate checks. The six open violations
include four human-floor violations and two first-endpoint physical violations.
The 100/500 N labels are requested profile peaks, not achieved forces or tests
of sustaining those loads. The 24 independent applied rows contain 20 finite
passes and four zero-native initial backup halts. Ten cases actually enter
fixed Yield. Track-only raw Yield zeros and all physical metrics of initial
halts are masked as N/A using saved actual tick modes/native row counts.

The representative movie uses only `applied/strong_opposing_forearm`: a 2 N
known direct world wrench at link5 local `[0,.04,.12]`, independently initialized
from the recorded snapshot. It is not a spring-hand trial or part of the
accepted Stage4B continuous run. Its same-entry fixed-Yield/no-force comparison
reports 1.256484 mm added vector deflection; this is not another closed-loop
trial. It has zero applied Track QP correction steps. For intervention evidence,
the separate medium forearm case has 97 corrected steps; calibration mismatch
has 121 corrected Track steps and no actual Yield. The medium case's added
Yield deflection is only 0.000233 mm, so its motion must not be attributed to
input rather than coasting.

The movie fully decodes 52/52 frames at 1280x720/20 fps (2.6 s video). Its
poster is copied from decoded frame 2 at actual t=12.100 s and actual force
2 N; it is not a synthetic pose. Video bytes and source data are unchanged by
poster selection. Headers explicitly identify an independently initialized
direct-wrench replay. This is local rendering QA, not external media delivery.

Reproduction (choose a fresh output directory):

```
python -m pytest -q tests/test_stage5_visuals.py
python -m kuka_table_sim.stage5_visuals \
  --screen-root results/stage5-direct-screen-grid-20261118 \
  --applied-root results/stage5_boundaries_20261118 \
  --out /tmp/stage5-visuals-reproduced \
  --video-case results/stage5_boundaries_20261118/applied/strong_opposing_forearm
```

The generic render command initially chooses frame zero for the poster; this
delivery selects the existing decoded force-plateau frame instead. Missing
reserve-error measurements remain N/A; initial reserve values are not errors.

The later independent `results/stage5_boundaries_20261118/audit.json` supplies
`applied_rows.reserve_comparison` for seven cases whose actual path executes
the same initial full common suffix (2,581 fast steps). Its maximum-prefix
comparison error is zero except approximately `1.0658e-14 J` for E_above and
both_below. Other cases follow different Track successors and retain N/A for
this particular same-initial-route comparison. The original plotted metrics
are preserved; the additional matched-route audit is a separate source.
