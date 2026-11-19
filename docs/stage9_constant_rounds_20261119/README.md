# Constant-force, independently refilled 200 mm rounds

New opt-in scenario; historical Stage8 remains unchanged and selectable at
`302770c7e50da06715c8100db4f89c4b2f1a4649`. The completed uninterrupted mission and qualified validation are recorded
in RESULTS.md; final strict reader40/40 and731 full regressions pass.

## Declared configuration

- Command radius0.100m, diameter0.200m, original centre,30s period and
  20.943951mm/s nominal speed; controlled continuous entry.
- Track and captured-circle force target exactly10N; force amplitudezero
  configured before warmup. Contact reacquisition retains the verified slow
  approach and C2 ramp, with zero force endpoint slope/curvature. Brake and
  both Yield variants retain the same fixedpiY and original physical checks.
- Initial available controller account3J, upper capacity8J (Ec4J/cap9J).
  Initial/cap/refill human account8mJ. All dissipation creditszero.
- Continuous independently observed no-human dwell0.300s; payments bounded
  by3mJ/s at10ms opportunities. Known ramp windows remain active even at
  zero force/power. No payment in contact or after terminal latch.
- Track payments are an explicitly user-authorized extension to the earlier
  Yield-only study. Each paid jump simultaneously subtracts/adds equal energy.
  Full remaining refill and the incremental jump resettle both accounts over
  the exact native prefix/common termination, including caps/pending commands.
  A cached task prefix is reusable only when its exact zero-correction command
  binding, both post-payment zero-optimum envelopes, current raw/shaped stream
  and actual original-model dispatch remain valid. Other QP prefixes are new.
- Every primary pulse is installed one fast tick before onset and newly
  certified under that immutable input. Actual onset again checks fullBH,
  Track, raw guards and current pair continuation. This is a commanded known
  experiment input, not contact estimation or denial of an external force.
- Weak and strong retain the old K/D/ramp/hold templates. Medium strength is
  configurable; original and1.5x probes are retained because the larger tank
  gave respectively0 and28ms of >.01Nm intervention. The2x candidate uses
  K48N/m,D6Ns/m, unchanged5mm anchor offset and.1/.4/.1s ramp/hold/release.

## Reproduction

```sh
cd /Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118
PY=/Users/carl/code/contactPassivity/.venv/bin/python
caffeinate -i $PY -m kuka_table_sim.stage9_study --probe-medium --medium-strength-scale 2 --out results/NEW_medium_probe
caffeinate -i $PY -m kuka_table_sim.stage9_study --medium-strength-scale 2 --out results/NEW_constant_rounds
$PY -m kuka_table_sim.stage9_evidence --results results/NEW_constant_rounds --out results/NEW_audit.json
$PY -m kuka_table_sim.stage9_visuals --results results/NEW_constant_rounds --out results/NEW_demo.mp4 --plot results/NEW_diagnostics.png
$PY -m pytest -q
```

Native timestep0.25ms, fasttick1ms and slow reserve/payment period10ms.
Packet delivery precedes actual raw guards; E priority and shaping semantics
are preserved. These are finite deterministic offline simulation checks,
not continuous, robust, realtime or hardware guarantees. Source archives,
invocations, rejected probes and original Stage8 evidence are retained.

The requested default now contains **only the three gated human windows**.
No automatic ordinary/terminal Yield follow-up is synthesized. `--yield-followup`
selects the preserved old diagnostic input and does not satisfy the new onset
scope. All candidate-duration trials still replay the entire original physical
and two-ledger continuation. `--brake-duration-profile extended` appends only
.40/.48/.64s of the SAME fixed law; `legacy` preserves the old duration family.
The Stage9 actuator wrapper realizes the solved torque before prediction and
rechecks the original affine/soft/lex/objective tolerances and native plant;
legacy callers retain their original candidate path by default.
