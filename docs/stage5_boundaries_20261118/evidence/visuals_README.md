# Saved Stage5 visual evidence

62 deterministic screen rows and 24 independently initialized applied cases
are displayed separately. Open-prefix completion, hypothetical backup
feasibility and applied finite checks are distinct; these plots establish no
uniform envelope. Actual counts: 56 completed open screens, 40 hypothetical
backups feasible; 20 applied finite passes and four zero-native initial halts.

`screening_grid.png` labels sites, direction frames, phases and declared
amplitudes; gray cells are untested. 100/500 N are unachieved profile targets,
not sustained-load results. `applied_results.png` masks Track-only Yield zeros
and initial-halt physical metrics as N/A. `applied_coverage.csv` preserves point,
direction, phase, magnitude and first-failure metadata. `summary.json` contains
the normalized metrics; absent reserve-error measurements remain N/A.

`representative_direct_wrench.mp4` replays only the actual
`applied/strong_opposing_forearm` log: 2 N direct wrench on link5 local
`[0,.04,.12]`, independently initialized, no spring model or new simulation.
52/52 frames fully decoded, 1280x720/20 fps, 2.6 s video. The same-entry
fixed-Yield/no-force counterpart gives 1.256484 mm added vector deflection;
this is not a second closed-loop run. This case has no applied Track QP
corrections; the separate medium and calibration cases provide those data.

The poster copies decoded frame 2 (actual t=12.100 s, actual force 2 N).
`provenance.json` records exact artifact/source hashes and decode QA.
Original source cases and the accepted Stage4B movies are unchanged.

Commands and limitations are documented in
`docs/stage5_boundaries_20261118/visual_notes.md`. Use a fresh `--out` directory
to reproduce; local decoded-frame QA does not imply external delivery.

The later `../audit.json` contains seven independently checked same-initial
full-suffix reserve comparisons. It is separate from the original plotted
metrics; unmatched successor routes remain N/A for that particular comparison.
