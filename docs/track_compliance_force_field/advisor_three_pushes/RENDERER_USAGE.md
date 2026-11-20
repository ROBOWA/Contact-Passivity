C advisor primary renderer

scripts/render_c_advisor.py renders saved actual poses and measurements only. It calls native kinematics to assert the material point matches the log within 1e-11 m; it never integrates, runs a controller, or edits the frozen execution package. Run from the track/compliance C worktree with the existing environment containing MuJoCo, NumPy, Pillow and Matplotlib. No installation or helper compilation is automatic.

The input is a C-local run root containing run/physical_log.npz, run/ticks.json, run/inputs.json, run/config.json and native_model.mjb. A run/native_model.mjb fallback supports existing output layouts. Each source file is snapshotted and hashed; changed sources invalidate completion. Four native rows per control tick, monotone gap-free clocks, pre-step H/tick alignment, eta=1.15 mJ and pH=−F·v are checked.

For a pilot layout preview, from the C worktree:

    PYTHONDONTWRITEBYTECODE=1 /Users/carl/code/contactPassivity/.venv/bin/python -B scripts/render_c_advisor.py \
      --run-root results/track-compliance/outputs/force_field_v1/advisor_three_pushes/exploration/medium_default_03 \
      --preview results/track-compliance/outputs/force_field_v1/advisor_three_pushes/presentation/renderer_layout_preview.png \
      --at-native-time 26.386

Preview PNGs and their JSON receipts must use new names under advisor_three_pushes/presentation. They carry PILOT PREVIEW / NOT FINAL QA labels. No MP4 is created and no final candidate is selected.

For a later final encode:

    PYTHONDONTWRITEBYTECODE=1 /Users/carl/code/contactPassivity/.venv/bin/python -B scripts/render_c_advisor.py \
      --run-root results/track-compliance/outputs/force_field_v1/advisor_three_pushes/FINAL_RUN \
      --encode --name C_advisor_primary_v1 \
      --final-audit results/track-compliance/outputs/force_field_v1/advisor_three_pushes/FINAL_NATIVE_AUDIT.json

The external audit must identify the absolute run_root, status PASS, and boolean true checks named three_admitted_pushes, first_actual_guard_human, continuous_actual_run and native_physical_ledger. Its hashes object must bind the exact relative file keys run/physical_log.npz, run/ticks.json, run/inputs.json, run/config.json and native_model.mjb (or the actual fallback model key). The renderer consumes this independently produced audit; it does not generate a PASS audit or substitute its observations for causal/control metrics.

The final gate independently checks exactly three ordered weak/medium/strong input windows, complete native coverage, first actual raw guard HUMAN→Brake during strong, no tick failure, and actual admission receipts if run/rounds.json is present. Where receipts are absent, the hash-bound external admission check supplies that attestation. Failed gates write no video. An incomplete pilot cannot be final-encoded.

The 1920×1080 layout uses a fixed 1250×700 native scene at left, azimuth 45°, lookat [0.27,0,0.34], distance 1.35 m, elevation −24°. The exact material point and actual force arrow are shown at 0.12 m/N capped at 0.18 m; robot motion is unexaggerated. Right plots retain all native samples: actual force components/magnitude, pre-step H versus contemporaneous raw threshold and reserve with eta=1.15 mJ, and actual Fn versus 15 N. Full recorded traces supply context; only the cursor identifies the current native clock. Badge text distinguishes active Track field solves from saved commands and Brake execution. The strong reserve-reached label appears only after the actual HUMAN guard.

Final pixels use the neutral caption “Actual native simulation · one continuous C ON run”; audit/review workflow status remains in the external manifest. Preview images retain their PILOT / NOT FINAL banner. The H plot labels the physical floor at 0 mJ separately from eta and the raw reserve threshold, and the live readout shows the signed H−raw gap. Crossing the raw threshold above zero is distinct from exhausting the physical account.

The default schedule uses one unbroken ON clock: ordinary wipe 1×, weak 0.4×, medium 0.2×, strong 0.4×, ±50 ms around the actual HUMAN guard 0.05×, saved Brake 0.4×, Recover 2×, resumed final Track 1×. Yield remains 1×. Optional --idle-speed N explicitly labels idle compression; default is 1. Segment boundaries are exact. Rates are adjusted downward slightly to fill integral 30 fps frames and the actual rate is shown. There are no cuts, omitted intervals, interpolation, extra holds, or invented continuation. Frames use actual past/left native samples; the last native row represents its saved interval through t_end.

Native input onset, actual force peak, release start and release end are explicit frame-map knots for every push. Actual HUMAN guard, first scheduled Delay and first physical Brake are also bound to saved native rows. All are mandatory representative decoded frames, including a one-millisecond Delay interval stretched to an integral video-frame interval with its actual playback rate labeled. Pending Track commands, scheduled Delay and physical Brake retain distinct execution labels; the schedule does not call all supervisory Brake time physical Brake.

Optional --matched-off-root adds a medium same-clock point-travel plot in millimeters. The tool checks model, initial state/accounts, configs apart from field enable/path, recorded source hashes where available, and the complete identical medium hand program. OFF must be disabled and its actual native prefix must cover medium release plus 0.3 s. It never independently shifts onsets or overlays an exaggerated robot. This matching check is not a causal-improvement verdict; final causal metrics remain the main agent's separate work.

A narrowly checked shorter OFF maximum_s is allowed, for example OFF=4.5 s versus ON=27 s. This is solely an observation-exit difference. Both run/runner_source.py files must match SHA256 5aadda04c6e5235d8b402035b9de57111a77a5c1895f6d01aab72f9759b42f8b: AST inspection confirms its run function reads config.maximum_s once, at line 148, only in the outer while exit. There is no control use in that function; a certified block already started can finish beyond the bound, so actual saved coverage is checked independently.

For this exception both roots must also carry INVOCATION.json and RECIPE.json. Full executed-module manifests, host/runner wrapper hashes, identical full weak/medium/strong selected push recipes and recipe field gains must match. Existing exact configuration comparisons retain every physics, solver, ledger, force/gain and scheduling field; only maximum_s is additionally excluded after the source evidence passes. The existing field-enable intervention and artifact-path exclusions are unchanged. A longer OFF bound, missing evidence, changed gains/source, different three-push recipe, or insufficient actual release-plus-0.3 s coverage is rejected.

The matched_OFF.checks manifest records both observation budgets and planned exit clocks, both actual saved endpoints, the OFF truncation flag, measured post-release coverage and the runner/source evidence. It explicitly records OFF_third_claimed=false and medium-only comparison scope; declaring the full recipe does not claim an executed OFF third interaction. No new MP4 was encoded for this matcher change.

The inset remains explicitly MEDIUM ONLY throughout the movie. Outside the medium window it shows a recorded comparison without a moving cursor, with “No OFF third/recovery comparison” beside it. It never borrows the ON third/recovery clock for the completed OFF medium.

Encoding uses the existing videos/work/media_helper executable with generic 1920/1080 arguments, avoiding the old Python wrapper's 720p assumptions and total-render deadline. Outputs use new names under advisor_three_pushes/videos:

- NAME.mp4 and NAME.json: encoded artifact and hash/source/camera/audit manifest.
- NAME.work/frames.json and frames.csv: every encoded frame's video time, requested/actual native time, index, rate, interval coverage, actual force/point/velocity/H/raw/reserve/Fn/mode/QP/field measurements and source identity.
- NAME.work/render_c_advisor.py: exact renderer source loaded for that encode, hashed in the manifest. An edit to the renderer during encoding invalidates completion.
- NAME.work/decoded/: full-decode inspection, representative sequentially decoded PNGs with exact PTS, their frame receipts and contact_sheet.jpg. First/last frames, mode/segment transitions, and sampled force/Fn/H/QP extrema are selected automatically.
- NAME.work/INTERRUPTED.json and any partial frame map preserve an interrupted encode.

The existing Swift helper performs a complete encoded-file decode; the wrapper verifies frame count, duration, 1920×1080, 30 fps and H.264 markers, then uses the existing decode_selected helper for representative encoded frames. It never declares independent QA passed. Successful encoding has status ENCODED_AWAITING_INDEPENDENT_REVIEW and zero completed final review rounds. The later two independent review/fix/re-review rounds are separate.

Implementation validation: the stopped03 pilot PNG was generated from actual left-native t=26.385750000034975 s at 1920×1080, with zero material-point FK error. No final MP4 was encoded or encoder path exercised during creation; that path will be checked by its full-decode gate when a final run is chosen. Pilot review and renderer creation count as zero final review rounds.

Clean-medium creation preflight uses the actual ON branch exploration/w1_gain0p1_medium/medium_selected and OFF run exploration/w1_gain0p1_medium_OFF. PNG-only previews and hash/clock/source receipts are in presentation:

| Preview | Actual left-native clock | ON / OFF fixed-axis travel at that clock | ON state |
| --- | --- | --- | --- |
| [Near 26.38 s](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/presentation/medium_w1_gain0p1_ON_OFF_2638.png) | 26.379750000034946 s | +9.191 / +2.776 mm | Track, SLIDE, field active, actual delta 0.3002 Nm, Fn 9.829 N |
| [Near 26.88 s](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/presentation/medium_w1_gain0p1_ON_OFF_2688.png) | 26.879750000037333 s | +21.802 / +5.124 mm | Track, SLIDE, field inactive as force releases, actual delta 0, Fn 10.040 N |

Creation checks: both 1920×1080 scenes use saved actual q/qvel, actual force and the material-point location with zero native FK error. The magnitudes and millimeter plot/readouts retain physical units; the 21 mm response is not visually exaggerated. The last saved sample inside the complete medium window gives +21.782 mm ON versus +5.122 mm OFF with the renderer's left-sample onset baseline. This differs slightly from the near-26.88 keyframe because the actual point settles during the final millisecond of release. Integral force-direction travel, installation-point displacement and native-sample fixed-axis displacement are distinct metrics.

The cached ON field targets in all 5,001 tick records were recomputed with the frozen central force_field.velocity_field implementation: quintic activation times vmax*tanh(gain*|F|/vmax), along actual F. Maximum target error and recorded-force observation error are both zero; peak target speed is 0.0393771 m/s. No gain*F approximation or fabricated OFF response is used. No diagnostic OFF target is displayed. The disabled OFF fast path has no cached field-objective records, rather than a populated zero-target record; config enabled=false and every actual OFF QP delta is zero. NATIVE_READBACK's nonzero OFF field_active_s must not be used as proof of an active behavioral objective.

Preview scope/creation-QA issues: the resumed ON child has no run/config.json, so these preview-only in-memory adapters explicitly hash/read ../prefix/config.json and ../SOURCE.json. They do not alter source files or the production loader/matcher. ON declares two pushes, whereas OFF also schedules a future strong push at relative 6 s, outside both observed prefixes. These are not a strict full-final-config match: the receipts record those two scheduling differences, mark full_final_match=false and claim no OFF third. The actual realized weak/medium input JSON is byte-identical, full source-module manifests match, and all 11,204 pre-medium native rows match exactly in q/qvel, actual torque/control, human point/velocity/force/power and both accounts. OFF covers release plus 1.3 s. This supports the scoped medium visual comparison without loosening the final renderer gate.

Visual creation-QA: marker and actual-force arrow are visible; header, clocks, plot cursors and mm readouts are legible. At true scale the body-point movement is modest in this camera view, so the explicit mm plot supplies the response scale. The prescribed camera still crops the pedestal/table legs; it preserves the interacting arm/point/tool/tabletop. Near release the truthful inactive-field/zero-delta badge is retained. The third display title is SUSTAINED BLOCK / HUMAN RESERVE, with internal name strong unchanged; it implies duration/account limitation, not the largest instantaneous force. Reserve-reached and physical-Brake labels still require the recorded actual guard and scheduled phase. These are creator checks, not independent final presentation review. No MP4 was encoded and no final review round was completed.

Additional creator inspection of both actual PNGs found no clipping of the interacting arm, human marker, tool or tabletop and no unreadable plot labels. The fixed camera is retained; pedestal/leg framing is not treated as missing interaction motion. The bounded follow-up fixes address medium-only inset scope, mandatory per-input decoded event frames and actual Delay/Brake timing. Existing previews are preserved; a final whole-run video still requires the closed external native PASS and later independent media review.

Read-only timing-map preflight used the already FAILED selected_D120_ON_v1 diagnostic, not the running final candidate. Its saved HUMAN/Delay tick at 32.298000000063205 s and first physical Brake at 32.29900000006321 s map to consecutive frames 584/585; the 1 ms native Delay occupies one 30 fps video interval at an explicitly recorded effective 0.03× rate. No image or movie was rendered for this check. That diagnostic stops before the strong release, so it supplies neither final completion evidence nor those missing release keyframes; final encoding still requires full input coverage.

Creator polish for C_advisor_three_pushes_v2 changes only the visible caption to “Recorded physical Brake onset: t=… s”. Its timestamp, labels elsewhere, timing, native inputs and ON/OFF runs are unchanged. All v1 artifacts remain preserved; v2 has a new renderer source archive/hash and awaits independent re-review of its exact encoded SHA.
