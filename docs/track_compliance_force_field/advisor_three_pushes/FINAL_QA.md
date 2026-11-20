# Final advisor movie QA and delivery

**PASS — both independent reviews of the same final MP4, including actual review → caption fix → new-file re-review. No remaining findings.** This is finite simulation evidence, not a robustness/invariance or zero-jerk guarantee.

Primary [C_advisor_three_pushes_v2.mp4](../../../results/track-compliance/outputs/force_field_v1/advisor_three_pushes/videos/C_advisor_three_pushes_v2.mp4):9,334,292bytes,1920×1080,H.264High/4:2:0/faststart,30fps,1029frames,34.3s. Actual simulation23.136s,continuous23.180–46.316native seconds; all playback-rate changes are labelled.

SHA256 **`53410a0bd8bfb3bef2c1bf2f7c4b4567965a01110ff1fc78189075520f65d127`**.

| Review | Decision and exact-file evidence |
|---|---|
| Native validation |52/52 PASS;92544native intervals,23136fast ticks; original-source/hand/field/actuator/ledger checks|
| Round1,Hegel,C context |[Post-fix control/causal PASS](../../SELECTED_D120_ON_V2_SHORT_HOLD_MOVIE_V2_ROUND1_REVIEW.md); independent full decode,27 visually inspected encoded frames,all1029 frame records checked|
| Round2,Halley,separate C context |[Post-fix presentation PASS](FINAL_ENCODED_REVIEW_ROUND2_V2.md); independent full decode and PTS for all1029frames,97 complete-frame contact-sheet samples,critical full-resolution frames,all-frame scene/cursor/caption checks|
| Repair and re-review |LOW C2-P01 caption ambiguity resolved; renderer differs by exactly one caption line; frame JSON/CSV and native hashes identical; both reviewers bind new MP4 SHA|
| Local delivery |Exact movie handle in QuickTimePlayer PID4327; app frontmost; SHA unchanged. Playback state not asserted|

| Event | Native s | Encoded frame,zero based | Video s |
|---|---:|---:|---:|
| Weak onset |24.681|46|1.533333|
| Medium onset / peak |25.981 /26.171250|115 /144|3.833333 /4.800000|
| Medium release end |26.881|252|8.400000|
| Sustained block onset / peak |29.181 /29.893|322 /376|10.733333 /12.533333|
| Actual human guard / Delay |32.298|584|19.466667|
| Physical Brake begins |32.299|585|19.500000|
| Strict Yield |32.539|630|21.000000|
| Paid/full-H Recover |35.579|743|24.766667|
| Actual measured Track handoff |38.179|783|26.100000|
| Scheduled connector finishes |38.316|788|26.266667|
| Final displayed source |46.315750|1028|34.266667|

Force at guard.244639N,actual Fn9.900930N; H1.212914433mJ≤raw1.213320727mJ=RH.063320727+eta1.15mJ. This is **human reserve reached**, not H=0. Third outgoing work before guard6.787085567mJ,matching actual H depletion. Actual backup H debit.062496711mJ<delivered.063320727mJ; genuine postguard E→H6.849584430mJ. First cause is the direct human guard with positive E headroom; no earlier executed proposal fallback. Actual Brake/Yield unload contact; Recover re-establishes it and8.137s actual Track follow.

Medium common-Track both-force>.1N intersection(.79625s): actual signed force-direction travel ON21.907443/OFF5.029067mm; central target RMS10.001755/29.433842mm/s.761 meaningful active-field commands,peak applied correction.432801Nm. Fixed-axis whole-.9s endpoint displacement21.776085/5.120925mm is a different metric. Weak peak.029211N,correction0. All Track Fn9.232184–10.082596N including endpoints,over15N0s. Min available E2.789233J,H1.150416mJ; E/H closure≤8.22e-14/7.81e-17J. Original slew caps are reached during Brake/Recover; finite-difference jerk peaks7850.313rad/s³ with no configured jerk bound. No physical-limit or ledger relaxation.

Artifacts below are relative to `results/track-compliance/outputs/force_field_v1/advisor_three_pushes/`:

- `FINAL_QA_ACCEPTANCE.json`: exact-file gate and both receipt hashes.
- `audits/selected_D120_ON_v2_short_hold_native_01/`: native audit/CSVs,derivatives,guard/account/source evidence.
- Its `encoded_round1_v2_postfix_01/ROUND1_RECEIPT.json`: final Round1; native/encoded event table and decoded contact sheets.
- `audits/C_advisor_three_pushes_v2_encoded_round2_postfix_01/FINAL_RECEIPT.json`: final Round2; `FINAL_REVIEW.md`,`FINDINGS_CLOSURE.json`,six `V2_contact_sheet_all_phases_*.jpg`,all-frame pixel/cursor/source checks.
- `videos/C_advisor_three_pushes_v2.work/frames.json` and `frames.csv`: exact time-to-frame/playback map; JSON SHA256 `36b84d9a4c8dcb46fce8b96cc5d09ce48fcc49b15ac7e83cd3dc68d2323ab287`.
- `videos/C_advisor_three_pushes_v2_codec.json`: actual MP4 atoms/SPS; moov precedes mdat; profile100,chroma1.
- `DELIVERY.json`,`PRESERVATION_FINAL_NATIVE.json`,`SELECTED_D120_SHORT_HOLD_SOURCE_FREEZE.json`,`FINAL_COMMIT.json`,`MANIFEST.json`: delivery,preservation,source/config and final report commit/artifact hashes.

Full method/source/default-versus-selected parameters, failed attempts, approximate HOCBF/native mismatch, retained policies and telemetry limits: [RESULTS.md](RESULTS.md). Detailed historical and completed review packet: [FINAL_D120_REVIEW_PACKET.md](../../FINAL_D120_REVIEW_PACKET.md). Earlier v1 clip/reviews and old A09ce diagnostic remain preserved and are not the primary deliverable.
