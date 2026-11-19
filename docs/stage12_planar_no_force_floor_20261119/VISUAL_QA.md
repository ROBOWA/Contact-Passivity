# Stage12 actual playback / verified local files

All paths below are under
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/`.
These are actual native-log/pose playbacks, with no new physics evaluation,
stitched trials, synthesized ghost or fabricated H threshold intersection.

Primary case is `inward_oblique120_no_floor`, the original60.879s actual source
and audited link4 point. Its actual simulation duration is7.623s; encoded
1x duration is7.65s on the20fps frame grid. The contact-quality nominal-reference
failure causes valid stored Brake, then ordinary Yield and verified rejoin.
H guard is **not observed** and is labeled so on every video frame.

| Final selected artifact | Bytes | SHA256 |
|---|---:|---|
|visuals/inward_oblique120_no_floor/stage12_planar_primary_verified.mp4|1,211,027|a51668bffe44ad6b1132598f4ab638b265174d866506427147a83987fa6caba0|
|visuals/inward_oblique120_no_floor/stage12_planar_primary_slow010x.mp4|649,900|db15fed8bafc4c39e9a827cc417ed6e2a21cce443e732a66936c26caaa060dd2|
|visuals/inward_oblique120_no_floor/stage12_planar_primary_diagnostic.png|264,753|cd86df8132b36c8ad4d7f759fc978841278fdd519c0d27d6d121dfe1f6b8acd4|

The common path prefix for the table is
`results/stage12_planar_no_force_floor_20261119/`.
Full primary153/153 and slow100/100 frames decode at1280×720/20fps. The slow
clip is actual61.15–61.65s at0.1x,5s encoded. Sidecars have separate unique
stems and verified media/plot byte counts and SHA256. The early unselected
`stage12_planar_primary.mp4` shared its JSON stem with a PNG; that intermediate
JSON is plot metadata, not video metadata. It is preserved and excluded from
handoff. The CLI now rejects colliding video/plot metadata paths before writes;
a focused test covers this. No native trial or original artifact changed.

The primary decoded-keyframe manifest binds raw CSV source indices, actual
force vectors and times. Inspected encoded frames include:

- Full9 at61.32875s: Track, actual QP.374205Nm, Fn8.855174N, human force
  `[-.895056,.373649,0]N`, pH+7.543300mW and H7.535399mJ.
- Slow37 at61.33475s: Track, actual QP.378258Nm, pH+7.806061mW,
  H7.489369mJ, Fn8.509801N. This is before the actual fallback61.389s.
- Full11 at61.42875s: actual Brake, Fn.035809N, H6.802028mJ, QP0.
- Full14 at61.57875s: Brake, pH−6.028903mW (human incoming-positive),
  force `[-1.159873,.528169,0]N`; H recharges to7.480674mJ.
- Full16 at61.67875s: actual ordinary Yield while the same permitted input
  remains active, H8mJ. No extra Yield input or E-to-H payment is added.
- Full111 at66.429s: actual rejoined Track, Fn9.982770N, H8mJ, no force.

Native QP maximum is.381309938Nm; encoded-frame peaks above are sampled
display values, not a replacement for the native maximum. The displayed
marker is the known material point even when force is zero. Actual force ON
the robot uses the documented display scale/clamp and offset; geometry is not
a force-magnitude ruler. Since-onset motion includes wiping/coast and is not
a same-entry no-human causal displacement. The paid E→H card is cumulative;
only a dated actual jump denotes a recent payment.

The separate phase50 diagnostic changes actual source geometry/phase and E
bank, and must not be called a matched same-state comparison. Its full160/160
and0.25x42/42 frames decode. Inspected frame9 at50.44975s shows actual Fn
14.424604N, actual force `[.888160,.477834,0]N`, Track QP.328593Nm. Frame10
at50.49975s shows actual Brake, Fn.452938N, no QP. The hypothetical future
50.456s15.049173N candidate is rejected and never displayed as an applied
violation. Actual maximum Fn remains14.449780N. Exact filenames and hashes
are in `visual_manifest.json` at the Stage12 results root.

`prior120_matched_floor_comparison.png` is a separately verified same-start
floor-policy treatment display; its comparison JSON proves identical initial
arrays/model/input bytes. It shows why the disabled6N row permits a different
trajectory and the distinct nominal contact-quality blocker. All native
figures are raw/unsmoothed; positive task contact is explicitly Fn>.001N.

The independent six-case `case_table.json` uses the SAME actual settled fast
tick for BH−raw(RH+eta), with native minima kept separate. It also preserves
the gentle trial's failed finite-coverage halt while its executed physical
prefix audit passes. There is no claim of physical impossibility, arbitrary
input safety, continuous/intersample guarantee, real-time operation or hardware.
The readback/UI test log contains15 passes in.06s, separately from the parent's
main focused checks. No further source/controller/simulation work is needed.
