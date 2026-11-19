# Actual Stage11 playback and saved-data QA

The final source is the single uninterrupted native run at
`results/stage11_gravity_proximal_20261119/continuous_gravity_link4/`, admitted
from controlled entry with `3 J / 8 mJ`. Its runtime source snapshot is
`da70cb15d2445e77ee5ff0261592dc7e36172cef`. Subsequent audit/plot additions do not
alter that executed source. All files are local; no transfer, push or external
visual acceptance is claimed.

The absolute worktree prefix is
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/`.
Final visual files are under
`results/stage11_gravity_proximal_20261119/visuals/continuous_gravity_link4/`.

| Video | Bytes | SHA256 | Decode |
|---|---:|---|---|
| `stage11_gravity_link4_full.mp4` |15,298,529|`1df494dde8a2fa72e47a48037d6fd4a09a18bfe76f6876f5a805c2d507069841`|1,860/1,860 frames, 720p/20fps, 93.0 s|
| `stage11_gravity_link4_QP_010x.mp4` |984,709|`c5db4e9342576f6dbfc9b6650138a9a3cee239867724164a2504127b54584207`|140/140 frames, 720p/20fps, 7.0 s|

The full source interval is actual `23.180–116.173 s` (`92.993 s` simulation).
The slow clip is actual `57.4–58.1 s`, contiguous at `0.1x`. Encoded fixed-frame
sampling uses actual recorded left poses without interpolation or integration.
The full movie is not a stitched digest. The renderer loads the archived native
model, SHA256
`e000a2f824c8ded27174cfe5015ecd4ba345367ccdf3c7a7d59d75d1ed987d3f`;
frozen renderer source files and hashes are beside each MP4.

Both movies were fully decoded. Selected **encoded** frames were then inspected
for readable physical/energy overlays, not merely inspected before encoding:

| Frame | Actual source time | Locally inspected content |
|---|---:|---|
| Slow44 |57.61975 s|Track, actual QP0.0379258 Nm, human input: `p_H=-8.300638 mW`, H8 mJ|
| Full689 |57.62975 s|Track + actual QP0.0427659 Nm and incoming-positive work|
| Slow91 |57.85475 s|QP0.1592064 Nm, H7.27196 mJ; outgoing `p_H=+7.522475 mW`|
| Full707 |58.52975 s|Actual dated paid jump `+0.0300 mJ at58.521`; ongoing quiet refill|
| Full782 |62.27975 s|Ordinary fixed Yield, no QP; actual input force and negative outgoing power|
| Full1808 |113.580 s|Brake after genuine E raw guard from Track|
| Full1812 |113.780 s|Permanent same-policy TerminalYield, no contact/QP/restart|

The raw native QP maximum is `0.159207579974 Nm` in the medium window. A movie
frame need not coincide with the native maximum; full20fps's largest sampled
medium correction is smaller. The slow frame above almost reaches the native
maximum. The actual contiguous medium Track/QP/progress window is `334 ms`,
and its incoming-positive subset lasts `132.25 ms`. These are native-log
measurements, not counts of encoded frames.

`encoded_key_frames/manifest.json` records the full/slow source hashes, actual
source times, image hashes and preserved native AVFoundation decoding helper.
The contact sheet is an overview; individual 1280x720 decoded PNGs retain text.

## Read the overlays correctly

- `BEg` is the **actual** available gravity-settled controller bank, not a
  display correction to the old bank. Physical `P_a` is unchanged. Signed
  `deltaUg/dt` and residual debit are displayed separately.
- Each chamber uses its real cap and logged common reserve/raw switch/shaped
  threshold. Physical lower floors remain zero. The E guard marker uses the
  actual inequality; it is not shifted to make an intersection visible.
- The green `paid E->H` card is the **cumulative historical total**. A dated
  `jump +... at...` annotation identifies a recent actual payment. The medium
  incoming-power frame's historical0.207 mJ is the earlier weak-round payment,
  not a payment during active contact.
- The magenta known-material-point marker/leader is always drawn. Only the
  raw signed force arrow responds to actual human force; its raised display
  offset, `0.30 m/N` scale and `0.18 m` cap are stated in the video/footer.
- Full-video point/joint displacement is explicitly **since actual onset**;
  it includes ordinary wiping/coasting. It is not a causal no-human difference.
  The separate matched component `paired_link4_oblique4N/qualifying_pose.png`
  supplies that comparison with an identical starting augmented state.
- The third episode uses verified stored Brake after a solved candidate fails
  a future native force-floor check at `61.768 s`; actual fallback starts
  `61.760 s`. No H raw guard fires. H returns to8 mJ from signed human input;
  its subsequent Recover requires **zero H top-up**. Weak/medium Track refills
  are real conserved E-paid jumps, totaling1.566562665 mJ.
- Genuine E raw guard is `113.552 s`, from Track directly to Brake with no QP
  on that tick. The bank is15.005631867 mJ against raw15.007949561 mJ.
  TerminalYield begins113.673 s and stays latched through the2.5 s quiet
  observation. Quiet terminal power is not a new proximal-force compliance
  experiment; ordinary Yield motion also lacks a same-entry no-hand counterpart.
- Fd is10 N in Track and the captured circle; Brake/Yield are reference-free.
  The renderer leaves their Fd absent. Recover has the verified normal approach
  and smooth force ramp rather than assigning10 N to an open contact.

## Other actual-data figures and audits

`gravity_settlement.png` shows actual new E/H banks and thresholds, physical
actuator power versus signed conservative exchange, charged residual work and
the measured left-quadrature discrepancy. `diagnostic_timeline.png` retains
force, known input, actual QP, banks/reserves, raw power, payments/spill and modes.
`guard_and_fallback_zoom.png` separately shows the true E intersection and the
third fallback with H still above its raw switch. Its reader is the adjacent
`make_guard_zoom.py`; no simulation is run to create it.

`actual_nominal30_final/summary.json` and its comparison PNG use120,000 final
native samples. New E declines3→1.981944231 J with zero spill; the old-account
same-tape diagnostic gives3→8→1.213828654 J with0.768200915 J spill. Physical
q, qdot, actual torque, Pa, human/task forces are bitwise identical to accepted
Stage10's first30 s. The new bank is independently reconstructed within
`1.64e-14 J`.

Final independent saved-data audits are in the continuous source directory:

- `independent_gravity_audit.json`: **29/29** named checks over371,972 native
  steps; no lower clipping, unverified credit or physical violation.
- `independent_protocol_audit.json`: **5/5** check groups, three full-tank
  captured onsets, known active windows, all53 quiet/rate-bounded/conserved
  payments and actual post-payment banks.
- `final_native_metrics.json`: actual input strengths/durations, each input end
  and subsequent contact-free/full captured Track, post-Recover47.091 s Track,
  force errors and signed conservative/residual work.

`visual_manifest.json` gives exact paths, bytes/hashes, decoder counts and these
scope distinctions. Native sampled verification and local representative visual
inspection are not a continuous/intersample theorem, unknown-gravity/estimator
robustness, real-time execution, hardware safety or receiver final approval.

Reproduce with fresh output names, from this worktree and its project Python:

```sh
python -m kuka_table_sim.stage11_evidence audit --results results/stage11_gravity_proximal_20261119/continuous_gravity_link4 --model results/stage11_gravity_proximal_20261119/continuous_gravity_link4/native_model.mjb --out /tmp/stage11_audit_reproduction.json
python -m kuka_table_sim.stage11_evidence protocol --results results/stage11_gravity_proximal_20261119/continuous_gravity_link4 --out /tmp/stage11_protocol_reproduction.json
python -m kuka_table_sim.stage11_visuals --results results/stage11_gravity_proximal_20261119/continuous_gravity_link4 --model results/stage11_gravity_proximal_20261119/continuous_gravity_link4/native_model.mjb --out /tmp/stage11_full_reproduction.mp4
python docs/stage11_gravity_proximal_20261119/make_guard_zoom.py --results results/stage11_gravity_proximal_20261119/continuous_gravity_link4 --out /tmp/stage11_guard_reproduction.png
```
