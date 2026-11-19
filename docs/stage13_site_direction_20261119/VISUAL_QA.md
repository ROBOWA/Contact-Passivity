# Single active-interaction compilation / 仅交互 active 段合辑

One delivered MP4 only:
`results/stage13_site_direction_20261119/stage13_active_interactions.mp4`.
Size7,875,842bytes; SHA256
`52c79e01e3fa70ad2f0edd6e7935f5b1c448decfa0ec29ace05881ae2076debf`.
1280×720,20fps,1,030/1,030 decoded frames,51.5s encoded. It concatenates10
independent actual cases,103 frames each, without cards, fades, inactive
transitions or invented continuation. It is not one continuous simulation.

Human-active definition is the independent known input window AND actual
force norm>0.001N AND a complete executed native substep inside that window.
The frame schedule samples every50 native0.25ms steps (0.25× at20fps), with
no interpolation and no appended/repeated endpoint. All frame source indices
are in `stage13_active_interactions.frames.csv`; every first/last active
complete source interval is in `shot_index.json`. Total selected active native
intervals sum12.77675s. Encoded shot ends are quantized to normal frame periods;
each shown frame is an actual valid active sample, with actual timestamp.

Every shot has visible controller available E and human H plots, same source
window and moving actual-time cursor. E scale0–2.3J, H0–8.5mJ and colors are
common across cases; orange is the actual raw switch, teal is QP shaping.
Native start balances and actual held-past packets align with each frame.
No future packet is used at the clip's left edge and no guard line is moved.
Chambers show the original cap8J/8mJ independently. The model-based gravity
account and human account remain separate; a payment card is cumulative.

Each title gives case/site/body/direction and0.25× rate. Physical body/local
attachment, command world direction, actual mode, Fn/FH/pH and QP are visible.
The native MJB and recorded q are used without dynamics integration. Every
rendered frame independently checks FK of the case body/local material point
against the logged actual human point (maximum error0m in this compilation).
The force arrow is the actual world force ON the robot: inward arrows have
their TIP at that real point, outward virtual pulls have their ORIGIN there.
No100mm glyph offset is used. Display scale0.10m/N with0.15m upper cap is
disclosed; actual measured force values remain in the card. All cases use the
same camera/scale. No ghost or unmatched counterfactual is synthesized.

QA extracts36 exact encoded first/middle/last/guard-bracketing frames using
sequential AVAssetReader frame INDEX and verifies PTS=n/20. All10 mid-shot
frames and the positive S5_D1 guard were viewed. For example encoded642 is
actual61.4915s in Brake, displaying the dated genuine H guard61.485s,
2.11462mJ<=2.12640mJ, both account plots and actual link5 point/force. Frame641
is the uniform-grid pre-event sample; no extra nonuniform event frame was
inserted. The same applies to S5_D2/D3. Exact source event values remain in
the shot manifest; video samples do not invent exact event timing.

`video_work/all_case_contact_sheet.jpg` and
`video_work/encoded_case_keyframes.json` bind the decoded visual checks.
Intermediate images/scripts/logs are explicitly under owned `video_work` or
`video_preview_work`; there are no extra delivered per-case MP4s.

The first selected-preview helper used AVAssetImageGenerator time seeking;
its strict timestamp check caught an adjacent frame at32.05s. The master had
already encoded and fully decoded correctly. QA alone was replaced by exact
sequential index extraction, with unchanged master SHA and no re-encoding.
The original executed render source and failed helper/log are preserved under
video_work. `QA_recovery` records that provenance in the final metadata.

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.stage13_video \
  --plan results/stage13_site_direction_20261119/plan.json \
  --out results/NEW_stage13_active_interactions.mp4 \
  --work-dir results/NEW_stage13_video_work \
  --playback-rate .25 --force-tolerance-N .001
$PY -m pytest -q tests/test_stage13_video.py
```

10 focused schedule/arrow/held-packet/empty-case tests pass. The independent
evidence reader checks all1,030 compiled frames with0errors: exact active
complete windows, uniform stride50, body/local FK, force/pH/startE/startH and
same-time rawE/H all match. Minimum encoded-frame force is.00100042656353N.
That readback binds the frozen final master JSON/CSV/video hashes. The movie
is local simulation evidence, with no remote receipt, hardware or real-time
claim.
