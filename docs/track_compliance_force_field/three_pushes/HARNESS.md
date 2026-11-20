# Host-only result-recording scalability repair

The first C attempt remained a valid actual prefix, not a physical failure.
At about20 simulated seconds it had consumed about15 wall minutes. A one-second
Mac `sample` of OUR C PID26504 found548/774 samples in `gc_collect_main`
(about71%); physical footprint2.1GiB, peak2.3GiB. Original result writing made
finite-converted copies of whole ever-growing lists while automatic cyclic GC
repeatedly walked the live history/certificate graph.

Version2 changes ONLY the copied host runner, not any of its158 controller,
solver, model, ledger, admission, certificate, input or field modules:

- Stream top-level result lists one finite-converted record at a time. The
  finite conversion matches the original (including NaN->null, NumPy, tuples).
  Four mixed cases produce BYTE-IDENTICAL strict JSON to the original writer.
- Disable automatic cyclic collection in this standalone process and explicitly
  collect after each SUCCESSFULLY committed native batch. Dead private branches
  are released at known transaction boundaries; no native command or guard
  changes, no wall-clock condition influences a physical decision.

Execution v1 is frozen in `execution/`; v2 in `execution_v2/`, with separate
EXECUTION_SOURCE manifests and runner hashes. A stays untouched. Both have the
same initial state, planar spring-hand protocol, credit policies, default C
field, thresholds/priority/budgets and original finish admission. All158 module
bytes match. v2 restarts the ENTIRE continuous scenario from its original
admission; no concatenated/spliced prefix is used as a new simulation.

Before selecting v2, compare its saved initial native prefix to v1 and A OFF,
including commands, all physical channels, E/H and positive task-credit deposits.
Keep v1's partial checkpoints/logs/process identity separately and explicitly
label its host-performance interruption. No arbitrary experiment wall deadline
is introduced. The final video must use only one selected continuous ON history.

Evidence: `three_push_ON_profile.txt`, profile command log,
`HOST_HARNESS_CHECKS.json`, source manifests and per-attempt process/invocation
records under the C three-push output root. Reproduction:
`scripts/run_c_three_push.py --stream-harness --arm ON --label ON_v2`.
