# Read-only Stage 6 evidence reader

`kuka_table_sim/stage6_evidence.py` reads completed saved artifacts only.
It performs no controller evaluation, dynamics, integration, simulation,
parameter search, state mutation, or writes to either input run. Native
geometry checks call FK/Jacobians on the saved q/qvel; no MuJoCo step or
forward dynamics is run.

Frozen executable SHA256:
`4f98ce66ae314785987a394fa1ce0af88850125b8cebfd695513cc0c4b8724aa`.

Run after the repaired runner has written its final `summary.json`:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage6_evidence \
  --accepted results/stage4b-continuous-attempt6-20261118 \
  --run results/stage6_solver_20261118/continuous_default_repaired \
  --out results/stage6_solver_20261118/continuous_default_repaired_evidence.json
```

Choose a fresh output path; existing audits are not overwritten. Missing final
runner summary raises an explicit error rather than accepting an unfinished
prefix. `--skip-kinematics` is available for development readout, but cannot
pass the full geometry audit gates.

## What the JSON records

* Every one of the 50 native arrays: first differing row/time, exact numeric
  bits, string values, and common-prefix identity. String storage widths are
  ignored when values agree: a partial `<U5` array versus a full wider Unicode
  array is not physical divergence. Numeric signed-zero differences remain
  visible. Physical-channel first divergence and applied-torque first
  divergence are reported separately, without assuming 63.212 s.
* Initial snapshot physical/controller/previous-torque signatures, all initial
  NPZ arrays, frozen configuration parameters, and original runner AST identity.
  Archive-byte equality is retained separately from semantic identity.
* E guard event/tick/previous actual mode, current raw/shaped thresholds,
  reserve pair, same-time balances independently obtained from native log,
  latest received packet and pending future packets, block/pending-command
  fields, the next realized command samples, and prior actual solver-failure
  fallback events. Event `mode` is post-transition; direct E-from-Track is
  checked using the previous actual tick rather than mistakenly demanding
  `event.mode == Track`.
* Weak/medium/strong actual correction and mode coverage; pre-H-guard strong
  correction count; paid transfers and conservation; recovery/rejoin events;
  no transfer in contact/outside ordinary Yield or after latch; no task restart.
* Native sampled floor, work/jump closure, actuator amplitude/slew, force,
  joint and FK-derived workspace/speed margins in original units. All use
  existing named tolerances. Endpoint and intersample verification is retained
  as the source runner's prefix/joint-successor gate record, not invented from
  missing endpoint log fields.
* Actual signed/positive Yield human work, sampled positive power, shared fixed
  policy IDs, phase range, and the existing same-entry measured-compliance
  counterfactual and coverage record. It does not relabel a coasting scalar
  excursion as added human deflection.
* Numerical repair counts, individual iterations/timing, weighted slack
  budget, J, original-unit row/box errors, and optimality diagnostics. Identical
  QP dictionaries repeated within one committed block are deduplicated;
  identical-looking records from different blocks are retained. Rejected
  whole-proposal planning remains separately exposed in `attempts.json` and
  block planning wall times. Internal old-solver nonconvergence followed by a
  successful numerical repair is not called a supervisor fallback.

The old whole prospective queue was rejected at actual 63.210 s. Exact
identity of its successful **unapplied** prospective nodes 00/01 therefore does
not imply the old actual main trajectory was unchanged through 63.212 s. This
reader compares both **actual physical logs** to find the true cutoff.

A full requested actuator-queue snapshot is not independently journaled by the
unchanged main runner. The reader reports that field as N/A while retaining
recorded pending/block fields, realized commands and source continuation
verification. It does not manufacture missing queue state.

## Reader validation

Historical self-check:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage6_evidence \
  --run results/stage4b-continuous-attempt6-20261118 \
  --out results/stage6_solver_20261118/evidence_reader_historical_verified.json
```

The output has **31 checks**. Exactly two fail, as intended:
`E_raw_guard_directly_from_Track` and
`E_raw_guard_before_solver_fallback`. It sees the original 63.210 s solver
fallback and later E guard while already in Brake. All 50 arrays compare
identically against themselves, all initial/config and measured physical
checks pass, and no numerical recovery is fabricated. This is a test of the
reader, not Stage 6 demo acceptance.

`evidence_reader_function_checks.json` additionally records three passing
checks: Unicode-width-insensitive values, numeric signed-zero divergence,
and same-block-only QP timing deduplication.

Only the audit of the completed new physical run can establish the repaired
Stage 6 evidence. All claims remain finite, deterministic, known-input/native
sample evidence; no full contact-storage certificate, intersample/uncertainty
bound, realtime deadline, arbitrary human envelope, or hardware safety follows.
