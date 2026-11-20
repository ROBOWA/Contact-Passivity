# Watch the recorded C demo and actual S3 failure

The two new videos render the four **existing actual native trajectories**.
They do not run a controller, integrate the plant, change policies/parameters,
or animate any rejected candidate. Simulation source remains
`ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3`; reviewed evidence parent is
`eb77aefb2b97558a7208a07650c01ad48e72ccb1`. Pinned A ancestor remains
`7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96`.

Output directory, relative to the C worktree:
`results/track-compliance/outputs/force_field_v1/videos/`.

| Finished MP4 | Duration s | Frames | Bytes | SHA256 |
|---|---:|---:|---:|---|
| C_compliance_demo_ON_OFF.mp4 | 20.066667 | 602 | 3974136 | `97d177edb34d775c511f14213e3604c6af334ede391787388c053098aa94b594` |
| C_S3_failure_actual.mp4 | 14.466667 | 434 | 2119790 | `c20c942fb3599785be0fadaeb3166dd84155af36988e2f55db58ef04a748422b` |

- **C_compliance_demo_ON_OFF.mp4**: sequential S4 oblique and S3 normal-anchor-
  offset OFF/ON comparisons at **0.2x**. Both arms use identical native clocks,
  camera and geometry within each pair. Each segment covers their common
  recorded observation, including force admission and post-release motion.
  Live cards show actual world material-point velocity, current-force
  diagnostic target, human-force magnitude, table Fn, mode and native time.
  Charts show full native-sample table force, human force and material-point
  displacement projected onto the fixed input-offset direction, relative to
  input onset. OFF's target is diagnostic only. The field is not the command
  policy during Brake/Yield. No successful task recovery is claimed.
- **C_S3_failure_actual.mp4**: actual S3 ON release, stored Brake, Yield and
  Recover at **0.1x**, followed by a clearly labeled event replay at
  **0.0075x** (one actual .25 ms native step per 30 fps frame). A **2.0 s
  paused actual peak** and **1.5 s paused final Recover** frame are labeled
  explicitly. Native clocks remain visible during all pauses and rewinds.
  The actual table Fn trace retains all 4 kHz samples and the 15 N reference;
  no video-rate force subsampling hides the pulse. Charts show the full
  saved trace with a moving actual-clock cursor, including future-to-cursor
  samples as a clearly declared recorded-trace overview.

In the failure MP4, exact rejection-root frame 221 is at **7.366667 video
seconds**, exact peak frame 228 at **7.600000 seconds**, and the labeled peak
pause occupies **[10.966667,12.966667) seconds**. Both comparison segments
have 301 frames / 10.033333 video seconds; S3 starts at 10.033333 seconds.

Magenta marks the exact body/local human material point: S4 link4 or S3 link3.
A 7 mm radius display marker and projected label make it visible even behind
geometry. They do not move the point or rescale physical motion. There are no
force arrows, fabricated geometry, trajectory interpolation or displacement
amplification. The archived `native_model.mjb` is used with saved q and qvel;
only MuJoCo kinematics/rendering is called. Every rendered material point is
checked against saved `human_point` to 1e-12 m. Native force/velocity/target
values are read directly from the hash-verified actual logs/derived audit.

`S3_normal` means normal **ANCHOR OFFSET**, not fixed world-normal realized
force. S4 positive full-window travel is largely stored Brake/Yield fallback.
S3's active response reverses during release; neither clip proves stable
task-preserving compliance or resumed Track. The protocol, limitations and
matched-policy provenance remain in [BEHAVIOR_PAIRS.md](BEHAVIOR_PAIRS.md) and
[FINAL_EVIDENCE_AUDIT.md](FINAL_EVIDENCE_AUDIT.md).

## Failure events to check in the video

| Native clock s | Actual event |
|---:|---|
| 62.52800000020755 | Last accepted Track control tick; table Fn=0 N |
| 62.52900000020755 | Proposal rejection root / first actual Brake; table Fn=0 N |
| 62.53000000020756 | Failed **hypothetical** QP node; never executed or rendered |
| 62.53050000020756 | Actual Brake, last sampled table Fn=0 N before crossing |
| 62.53075000020756 | First sampled >15 N and peak: **61.11872621449434 N**, actual Brake, human force=0 N |
| [62.53075000020756,62.54725000020764) | All 66 actual over-15 samples, **16.5 ms**, Brake |
| 62.770000000208704 | Actual Yield begins |
| 62.850000000209086 | Actual Recover begins; no subsequent Track in this observation |

Prediction labels describe the rejection; all rendered poses belong to the
actual executed continuation. Pinned A's selected native upper-force policy is
advisory, while predictor affine 15 N rows remain hard. `prefix_verified`
does **not** certify an actual 15 N force bound.

## Reproduction, timing and finished-file checks

From C, with the existing shared Python environment (unchanged):

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. \
MPLCONFIGDIR=results/track-compliance/outputs/force_field_v1/videos/mplconfig \
/Users/carl/code/contactPassivity/.venv/bin/python -B \
scripts/render_c_force_field_videos.py --out /absolute/path/inside/C/new-video-output
```

Existing outputs are not overwritten. Native MuJoCo, Pillow, Matplotlib's
bundled fonts and the repository's existing Swift/AVFoundation H.264 helper
are reused; no package installation or shared-environment change. Swift module
cache, helpers and logs stay under the chosen C output directory. Compilation,
rendering/encoding and decode subprocesses have finite timeouts. Only C-local
rendering script/docs are committed; media stay in the C results directory.

Videos are 1280x720, 30 fps, H.264, 8-bit yuv420p, faststart, without audio.
`*.frames.json` maps **every** video frame to its segment, playback speed,
requested clock, exact actual native index/time, mode, forces, point, velocity
and target; `*.frames.csv` is the compact parallel readback. Sampling chooses
the saved past/left native row, with at most one .25 ms clock quantization;
no interpolated pose is invented. The two pair segments and failure replay/
pauses are independent declared shots, not an uninterrupted experiment.

Each completed MP4 is decoded in full with AVAssetReader. Representative
frames, including actual force peak and mode transitions, are extracted from
the **finished encoded MP4** and visually inspected, not just previewed before
encoding. Per-video JSON records codec/SPS chroma/bit-depth verification,
moov-before-mdat faststart, decoded frame count/duration, frame-map hashes and
representative-frame identities/hashes. Exact native annotations are compared
against original raw NPZ/JSON. `MANIFEST.json` binds model/input/source/video
hashes; `COMMIT.json` separates the rendering commit from simulation source;
`VALIDATION.json` records readback and finished-frame inspection.

The separate `scripts/audit_c_force_field_videos.py` audit reads all **1638
actual-row references** back against raw/derived NPZ and control-mode JSON,
checks CSV and synchronized clocks, verifies playback/pauses, and confirms
that all 66 over-15 native rows occur in the microscopic replay. It also
extracts exact root, last-Track and pre-crossing frames from the finished MP4.
Its results and complete shot/frame/playback map are in `RAW_READBACK.json`.

`INVENTORY.json` lists historical MP4s already present in C. In particular,
`docs/selective_comparisons/long60/video/kuka_C_blocking_K4_30s.mp4` and its
60 s variant are historical TCP-blocking K4 demos, source
`e73a86162d824e854244c9844ee84ca5d6a059a8`, **not this new material-point
field**. Paper/Panda/2D uncertainty videos likewise depict their own older
systems/scenarios and are not relabeled as current C evidence.

## Delivery

Only the two requested new MP4s are eligible for private Library upload.
`DELIVERY.json` records actual upload identities if supported, or the exact
observed tool/skill blocker plus local paths, byte sizes and SHA256 values.
No public hosting, other-service upload, repository push, or invented Library
IDs are used. Local links alone do not establish in-chat video delivery.
At completion this session exposed no personal Library MP4 prepare/finalize/
upload tool, Library skill or bundled prepared-upload helper. The available
Page-scoped file/HTML tools do not supply that workflow. Therefore no upload
was attempted and no `library_file_id` / `file_id` was generated; both verified
files remain local for another supported delivery route.

Request `track-c-demo-failure-video-20261119-05`; task/receipt
`7889ffd7-132a-415a-9f27-3bed6f63a00c`; turn
`01a1f752-0235-7f43-b4f0-2a8a464a645e`; session
`01a1f63b-981f-7361-b0d2-6662ddf847fa`, project research, C only.
