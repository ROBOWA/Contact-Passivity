# Verified local playback and evidence

All files remain local on the Mac. No video/log is pushed, uploaded or claimed
received remotely. ARTIFACTS.json contains absolute paths, byte counts and
SHA256; the identical result-root manifest is
`results/stage11_gravity_proximal_20261119/manifest.json`.

| Playback | File under `results/stage11_gravity_proximal_20261119/visuals/continuous_gravity_link4/` | Bytes / SHA256 |
|---|---|---|
| Full uninterrupted actual run,93.0s encoded |stage11_gravity_link4_full.mp4|15,298,529 / `1df494dde8a2fa72e47a48037d6fd4a09a18bfe76f6876f5a805c2d507069841`|
| Actual medium57.4–58.1s at0.1×,7s encoded |stage11_gravity_link4_QP_010x.mp4|984,709 / `c5db4e9342576f6dbfc9b6650138a9a3cee239867724164a2504127b54584207`|

Both are1280×720,20fps, native-model recorded-pose playback with synchronized
actual log overlays. Full1860/1860 and slow140/140 frames decode. The actual
continuous source duration is92.993s (23.180–116.173s); its final sample need
not coincide with the encoded50ms frame grid. Actual timestamps remain shown.
No stitched simulation, new dynamics or synthesized no-human ghost is used.

Readable figures in the same directory:

- diagnostic_timeline.png: actual force/active reference, applied QP, banks,
  raw/shaped thresholds, actual powers, payments and shaded modes.
- gravity_settlement.png: actual new E, common reserve/raw/shaped threshold,
  physical Pa, signed native deltaUg/dt, residual debit, cumulative work and
  explicitly measured quadrature discrepancy.
- guard_and_fallback_zoom.png: actual E-guard intersection separately from
  the third input's solved-but-rejected candidate. H does not hit its guard.

The actual first30s comparison is
`results/stage11_gravity_proximal_20261119/actual_nominal30_final/gravity_actual_nominal.png`.
The causal SAME-point component figure is
`results/stage11_gravity_proximal_20261119/paired_link4_oblique4N/qualifying_pose.png`;
it must not be substituted for an unperformed full-mission shadow.

## Encoded-frame and display checks

`encoded_key_frames/manifest.json` binds10 decoded full-video event frames,
two selected slow frames, video/frame-CSV hashes and actual source samples.
Examples checked against readable overlays:

- Slow44, actual57.61975s: Track, actual correction.0379258Nm,
  pH−8.300638mW, force norm3.034908N, H8mJ. Human incoming power is positive;
  H is at its cap, so overflow is explicit. Full689 gives the same sign.
- Slow91, peak QP among the encoded slow frames: the later pH sign is positive; it is a different
  physical portion of the interaction, not an incoming-power claim.
- Full707 shows the actual dated+0.0300mJ payment at58.521s.
- Full782/854 show actual ordinary Yield and Recover;1807/1808 straddle the
  genuine E guard,1812 and1859 show permanent quiet TerminalYield.

The green `paid E→H` card is a **cumulative historical amount**. Only the dated
bookkeeping-jump annotation represents a recent payment; an active force
frame's existing total does not imply a payment during contact. The known
link4 point marker is always displayed. The force arrow is raw signed force
ON the robot, visually0.30m/N capped at0.18m and offset(+.1,−.1,+.1)m, as stated
in the footer. Its length is not an uncapped metric-force drawing. Gold shows
the XY task reference at TCP height. Since-onset point/joint movement includes
wiping/coast and is explicitly not the matched counterfactual displacement.

## Durable sources

RESULTS.md, METRICS.json, ACCOUNTING.md, PROXIMAL_COMPARISON.md,
ROUTE_REVIEW.md, SUPERVISOR_READBACK.md and REPRODUCE.md give the measured
outcomes, genuine missed H-guard branch, commands and finite scope.
ARTIFACTS.json binds code commit6bb1998f7e324f1558b7985a7fb99de4a3551990
separately from the actual runtime source checkpoint da70cb1 and its135
frozen-source hashes. The later documentation commit does not alter physics.
Native model SHA256 is
`e000a2f824c8ded27174cfe5015ecd4ba345367ccdf3c7a7d59d75d1ed987d3f`.
The inherited raw Stage9 base field is historical; the adjacent Stage11
invocation and complete source copies are authoritative for this execution.
