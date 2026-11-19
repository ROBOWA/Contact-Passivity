# Verified local artifacts

Absolute paths, sizes and SHA256 are in ARTIFACTS.json. Everything remains on
the Mac; no external transfer or push is claimed.

Primary original-phase inward trial, under
`results/stage12_planar_no_force_floor_20261119/visuals/inward_oblique120_no_floor/`:

| File | Verified output |
|---|---|
|stage12_planar_primary_verified.mp4|1,211,027bytes;1280×720,20fps;153/153 decoded;7.65s encoded versus7.623s actual|
|stage12_planar_primary_slow010x.mp4|649,900bytes;100/100 decoded; actual61.15–61.65s at0.1×,5s encoded|
|stage12_planar_primary_diagnostic.png|264,753bytes; Fn/activeFd,actual planar force/power/work,BH/RH/raw/shaped,actualQP/progress,E and modes|

The matched floor6/OFF evidence is
`results/stage12_planar_no_force_floor_20261119/prior120_matched_floor_comparison.png`.
Its exact source-byte proof is prior120_floor_comparison.json.
Optional phase50 videos are separate diagnostics under visuals/phase50_inward120_no_floor;
they are not part of the original-phase trajectory or a stitched mission.

Encoded QP/Brake/incoming-power/Yield/Recover/rejoined-Track frames are checked.
For example slow37 at61.33475s shows Track,actualQP.378258Nm,Fn8.5098N,
H7.48937mJ,pH+7.806mW. Full14 instead shows incoming pH−6.0289mW after the
stop; signs are different measured portions, not contradictory labels.
All force samples have F dot table normal0. The known-point marker is always
visible; raw-force arrow display scaling/clamping is disclosed in the footer.
Since-onset motion includes wiping/coast and is not a matched deflection.

No H guard occurred. Plots show logged raw thresholds without moving a line
to fabricate a crossing. Source/decoder hashes and keyframe indices are in
visual_manifest.json and each encoded_key_frames/manifest.json. Initial
same-stem media metadata intermediates are retained but excluded from handoff;
only the unique `primary_verified` MP4/JSON and `primary_diagnostic` PNG/JSON
are canonical.

RESULTS.md, METRICS.json and result-root case_table.json provide the six outcomes,
including the failed gentle finite-tail fixture. REPRODUCE.md gives exact
commands. Control code checkpoint1ab8a18 is distinct from frozen pre-edit HEADb0
metadata; all actual operative source copies/hashes are verified identical.
