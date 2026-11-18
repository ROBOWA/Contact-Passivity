# Stage 8 continuation — exactly 200 mm commanded diameter

User correction: radius **0.100 m**, diameter **0.200 m**, initially period **30 s**
at the original 20.943951 mm/s reference speed. Prior 25/22.5 mm radii are
historical diagnostics only. The validated C2 recovery/paid rejoin and exact
controlled-entry adapter are retained. Original controller budget remains 3 J
available, human budget 4.2 mJ; no budget inflation or in-run resets.

The 22.5 mm background worker was stopped with a signal scoped to its exact
command after the correction. Its last saved checkpoint and files are retained;
no full-run completion or 200 mm result is claimed. The 25 mm actual finite
trajectory completed through paid Recover and fresh E-first terminal latch,
with the recorded earlier fallback instead of desired strong H guard.

Next gates: original-centre full-size geometry/actuator/force/whole-tool audit,
controller work affordability, feasible centre if needed with radius fixed,
then one uninterrupted full-size run. The optional bounded Brake duration
family will be independently verified without relaxing stopped-entry, slew,
force, physical floors or joint successor checks. This is finite deterministic
offline simulation, not a continuous/robust/real-time or hardware guarantee.

## Verified nominal geometry and funding limit

The original centre (x=0.528606353 m, y approximately0) remains physically
feasible at exactly r=.100 m, period30 s. A complete native lap passes16/16
physical/audit checks: measured XY spans200.076/200.055 mm, actual average
speed20.95159 mm/s (reference20.943951), path RMS.106808 mm, force range
9.686736–10.312940 N, whole collision+visual tool edge margin40.839686 mm.
The +80 mm controlled reference entry passes with no physical reset.

This lap has an **uncapped Ec0=20 J measurement account**, not the original
supervisor bank. Signed actual actuator work is1.017983 J net, but5.769072 J of
regeneration would spill at the original cap. Replay of its work against the
unchanged3 J available balance/4 J absolute cap first crosses zero at45.92675 s
if guards are ignored. The canonical lap requires6.787055 J of capped debit
headroom; all120,000 cyclic shifts of that measured one-lap stream still need
at least3.461303 J. These are ledger diagnostics, not physical alternate-start
runs or impossibility results for all policies.

A bounded centre-x=.495 m candidate preserves100 mm radius but is inadmissible:
joint4 first crosses the original margin during controlled warmup at22.497 s,
and later force drops below the Track6 N floor. Its complete logs remain
explicitly diagnostic after first failure; the centre is not used in the run.
Its work also fails the original bank cap. No controller gains, energy cap,
physical zero floor, table/contact law or force/actuator constraint was relaxed.

## Verified continuation refinement

An opted-in bounded ordered quintic-duration family80/120/160/240/320 ms
replaces only the stopping duration in candidate construction. Legacy80 ms
remains selectable. The first **whole** prefix+Brake+same fixed-piY certificate
that passes supplies both reserves, including actual queued/held commands.
Preview success alone does not admit it. Conditional secondary-hand timing is
derived from that selected duration; the hand gains/ramp/hold/release template
is unchanged. The archived25 mm rejection is retained and independently
reproduces80 ms failure;120 ms passes the actual integrated cache with
.008877802 rad/s stopped-entry speed below.03, positive floors and2.5 s fixedY.
See `brake_candidates.md` and the portable10 KB regression fixture.

## Reproduction

From this worktree (`PY=/Users/carl/code/contactPassivity/.venv/bin/python`):

```sh
$PY -m kuka_table_sim.stage8_circle --scale5 --out results/NEW_200mm_lap
caffeinate -i $PY -m kuka_table_sim.stage8_200mm_study --out results/NEW_200mm_supervisor
$PY -m pytest -q
```

Use `--help` for exact option spelling in the nominal audit CLI. The main run
starts from actual controlled entry, schedules one complete30 s nominal turn
before the phase-equivalent weak push, and preserves each push's physical-time
gains/ramp/hold/release. An earlier genuine E guard is allowed to end it; the
scheduled event sequence is not forced. Actual results and final paths follow.

## Preserved original-cap outcome and numerical/successor diagnosis

The actual original-cap run lasts25.101 s (23.180→48.281), ending in permanent
TerminalYield. It is a finite physical/ledger pass, **not the desired event
sequence**: stored fallback dispatched Brake at45.700 after a late prospective
QP failure; actual E guard latched at45.711 **from Brake**, not Track; strict
TerminalYield began45.781. Minima bE=.02161166425 J/BH=.0042 J, ledger closure
9.55e−14 J, positive sampled Yield power/work zero, coast-subtracted compliance
1.22549 mm over2.5 s. No weak/medium/strong main episodes or paid recovery
were reached. The scheduled one-lap setup was interrupted by actual limits.

The late45.709 QP is independently feasible: the narrowly enabled existing
certified numerical recovery handles OSQP inaccurate infeasibility after a
finite successful level1 optimum. Objective difference from an independent
original-unit reference is3.58e−16. The repaired ten-step hypothetical prefix
still has no certified tested successor: longer C2 stops exceed joint7 speed,
shorter stops miss the stopped-entry check. These physical rejections are
retained; nothing unverified was dispatched. A nine-step prefix has a valid
continuation. Neither solver success nor a complete nominal measurement lap
is claimed as supervisor/recovery acceptance.

A separate original-cap120 ms-primary diagnostic was stopped after the user's
capacity-priority correction; its last saved checkpoint/files are preserved.
The complete expanded-capacity scenario is separate under
`docs/stage8_200mm_capacity_20261118/` and new result paths, with bE0 fixed3 J.
