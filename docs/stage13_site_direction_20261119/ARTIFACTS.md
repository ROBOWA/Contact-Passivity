# Local deliverable / 本地交付文件

**Exactly one final MP4**:
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/stage13_site_direction_20261119/stage13_active_interactions.mp4`

-7,875,842bytes; SHA256
`52c79e01e3fa70ad2f0edd6e7935f5b1c448decfa0ec29ace05881ae2076debf`.
-51.5s,1280×720,20fps,nominal0.25×,10 hard-cut active shots.
-1,030/1,030 frames decode; independent source readback has0errors for every
  force/time/complete-step/body-localFK/pH/E/H/raw field.
-No preamble/fades/inactive/release/recovery gaps or after-halt dummy frames.
  Complete active sample predicate: known window AND |F|>0.001N. Selected
  native intervals sum12.77675s; encoded ends have ordinary frame quantization.
-Both account plots are visible throughout, with common E0–2.3J/H0–8.5mJ
  scales and orange RAW switches, moving cursors and true-point force arrows.

`shot_index.json` records each case/site/direction, native and compiled ranges,
source hashes, guard events and103 frames per shot. Its frame CSV is
`stage13_active_interactions.frames.csv`. Cases are ordered S3D1/D2/D3,
S4D1/D2/D3,S5D1/D2/D3,then the separate S4D2_P50 phase control. These are
independent components, not a continuous mission. No per-case final MP4 exists.

Other result-root evidence:

-case_table.json/.csv/.png:10-case metrics and comparative figure.
-summary_data.json and summary_table.csv: compact numerical readout.
-independent_video_frame_readback.json:all1,030 source-index checks.
-sites_verified.json and site_geometry_phase50.json:actual visual surfaces,
  ray/envelope distinctions, model/point/J_H proofs and second-phase validity.
-runtime_source_parity.json:all10 actual operative source archives match.
-Each runs/CASE contains native model/logs, inputs, actual solver/supervisor
  records and independent audits; adjacent invocation/source copies preserve
  exactly what executed. Owned QA images/scripts/logs stay under video_work.

ARTIFACTS.json gives absolute paths/bytes/SHA256 for canonical outputs. It does
not claim external upload or receipt. RESULTS.md is English+Chinese; PLAN.json,
SITES.json and METRICS.json retain compact committed provenance. REPRODUCE.md
gives the bounded commands without rerunning the old93s mission.
