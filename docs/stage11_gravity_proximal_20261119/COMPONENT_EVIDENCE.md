# Native component evidence / 独立短程证据

These are separately admitted component runs, not the continuous mission. The
actual physical/controller state is the archived Stage10 state at
`56.879000000180575 s`; each component explicitly starts a fresh supervisor with
`b_E=3 J` and `B_H=8 mJ`. No balance is reset inside a component. The subsequent
continuous demonstration must independently start from its controlled entry.

All paths below are relative to this research worktree. Their absolute prefix is
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/`.

## Actual proximal point and measured input

`results/stage11_gravity_proximal_20261119/geometry/anchor_geometry_v3.json`
identifies the immediate proximal link as **link4**, replacing Stage10's link5.
The material point is fixed in body coordinates at
`[0.0035663333701911916, 0.036660331846798816, 0.11215833317286493] m`.
It is an exposed visual-mesh triangle; it is approximately `6.58 mm` inside the
conservative native collision envelope. These are different geometric surfaces.
The static `geometry/selected_link4_native_geometry.png` labels the selected
point and the original link5 point at the same actual pose. Its cyan normal is
a geometric direction, not applied force or a new simulated interaction.

The selected input is the saved `probe_link4_oblique4N/inputs.json` spring–damper
hand: `K=200 I N/m`, `D=3 I N s/m`, a `0.2/0.4/0.2 s` ramp/hold/release,
from `57.18100000018201` through `57.98100000018201 s`. The installed command
precedes onset by `1 ms`; its actual body/local mapping is shared by the active
and no-human runs. The initial anchor-offset direction is
`[-0.39059879268038855, 0.8507252735450218, 0.35170881721726993]` in world
coordinates. The force direction subsequently follows the recorded spring and
damper dynamics. The setting name “4N” is not a measured force: actual norm peaks
at `3.7147441759657536 N` in this component.

## Applied QP, continued wiping and matched displacement

The exact pair is `probe_link4_oblique4N` versus `shadow_link4`. The proof in
`paired_link4_oblique4N/shadow_match.json` checks the same compiled model hash,
all eight initial arrays byte-for-byte, the same material point, fresh manager
state, configured rates/dwell and initial raw/shaped thresholds. The input
program is the declared treatment. Native timestamps and task phase match;
there is no interpolation or second-run state insertion.

| Measurement | Native result |
|---|---:|
| Contiguous actual Track and post-limit QP correction `>0.01 Nm` | `57.562–57.896 s`, `334 ms` / 1,336 native samples |
| Peak actual correction in the pair | `0.1592085226 Nm` |
| True TCP tangential speed in that qualifying window | `21.010–21.984 mm/s` |
| Same link4 point displacement relative to matched no-human state | `5.379–8.388 mm` |
| Displacement projected along actual push direction | `4.736–7.261 mm` |
| Minimum actual H in the qualifying window | `6.9466 mJ` |
| Actual QP plus positive incoming `f_H dot v_H` | `57.562–57.69425 s`, `132.25 ms` |

All 1,336 qualifying samples have force directed inward relative to the rotated
selected exposed-surface normal. The robot can move with the push while the TCP
continues tangentially: positive incoming work is `f_H dot v_H > 0`, equivalently
the outgoing port convention is `p_H=-f_H dot v_H < 0`. The human account may
therefore charge until its cap; that is not an E-to-H payment.

`paired_link4_oblique4N/qualifying_pose.png` and its CSV show the exact
qualifying window. In contrast, video “since onset” displacement includes
ordinary wiping/coasting and is explicitly not the matched causal displacement.

## Independent native audit and usable slow playback

`probe_link4_oblique4N/independent_gravity_audit.json` passes all **29 named
checks** over `8,008` native `0.25 ms` steps. It independently recomputes signed
potential endpoints, physical actuator power, mapped-point kinematics, the
scripted force, chronological accounts/payments/caps and actual physical limits
from the saved compiled plant. This is a saved-data audit, without dynamics
integration or new commands. Global component minima are `b_E=2.9420288423 J`
and `B_H=6.6408096195 mJ`; maximum chronological closure error is
`1.91e-14 J`. Actual work is `-0.8609318235 J`, conservative exchange is
`-0.9175437908 J`, and residual controller debit is `+0.0566119673 J`.
No real E guard or terminal event occurs in this short component.

The exact 720p/20fps playback is
`visuals/probe_link4_oblique4N/proximal_QP_component_010x.mp4`: `988,837 bytes`,
SHA256 `d8c52d4abc39afa9237312d2b0fdf87050d5008ddebeb90be0dd92d06f8732b9`.
It contains `140/140` decoded frames, `7 s` at `0.1x`, covering actual
`57.4–58.1 s`. The frame metadata and frozen renderer sources sit alongside it.
It is explicitly labeled **PREFIX**. The known-point marker is always drawn;
the offset force glyph uses raw signed force on the robot with the documented
display scaling/clamp. No no-human ghost is synthesized.

Reproduce audit and selected playback with fresh output names:

```sh
python -m kuka_table_sim.stage11_evidence audit \
  --results results/stage11_gravity_proximal_20261119/probe_link4_oblique4N \
  --model results/stage11_gravity_proximal_20261119/probe_link4_oblique4N/native_model.mjb \
  --out results/stage11_gravity_proximal_20261119/probe_link4_oblique4N/audit_reproduction.json
python -m kuka_table_sim.stage11_visuals \
  --results results/stage11_gravity_proximal_20261119/probe_link4_oblique4N \
  --model results/stage11_gravity_proximal_20261119/probe_link4_oblique4N/native_model.mjb \
  --out results/stage11_gravity_proximal_20261119/visuals/component_reproduction.mp4 \
  --start 57.4 --end 58.1 --playback-rate 0.1
```

The component does not establish a general contact envelope, continuous-time
passivity/intersample guarantee, unknown-gravity robustness, real-time execution
or hardware safety. It does not replace the continuous mission's separate
admission, round gating, paid refill and recovery evidence.
