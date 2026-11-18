# Stage 7 shaping activation contract

Scope: manuscript p6 §6.1 / Eq. (18), applied over the accepted Stage 6 source
`55de11b84fa8f727423e2bdb853dfa7142da9aa7`. No phase, gain, force, budget,
physical/numerical limit, timing or terminal policy parameter changes.

`DualSupervisor` now carries QP activity separately from its hybrid mode:
`_qp_active`, `_shaping_tick`, `_shaping_action`, and `_qp_activation`. These
are scalar state, preserved by `clone_supervisor`; theta arrays and queued
packet lists remain separately copied. A clone/forecast does not reset entry
state or mutate the actual supervisor.

The actual fast-tick order is unchanged: settle preceding executed work, deliver
latest valid paired packet, check physical floors and raw E guard first/H guard
second, check current continuation, then permit QP shaping. A guard tick has no
QP activation or limiter step. Brake, fixed Yield and TerminalYield freeze the
shaped values and end the QP-active interval.

On the first actual QP after an inactive interval, `activate_qp` copies **both**
latest raw switching thresholds. The event/decision is marked
`qp_activation=True`, `shaping_update='activation_init'`. This initialization
can legally exceed `gamma*Ts`; it is not an in-mode slew violation. Subsequent
active fast ticks use the clipped Eq. (18) update and are marked `limiter`.
Repeated same-tick consumers reuse the shaped coefficients without another
update. A mere new reserve packet does not initialize the filter.

Ordinary Yield→Recover activates only after the same-time actual guard and
recovery admission checks. Recover→Track retains the active filter and does
not step it twice. `fast_tick(..., qp_requested=False)` and
`begin_recover(..., qp_requested=False)` support a verified QP-suspended Recover
submode; its later first active QP initializes from the latest raw pair. A
suspended tick dispatches the verified continuation, not an unverified nominal
command. The current main's NormalApproach/Connector/Track nominal checks are
QP-active (an exact zero optimum is still a QP decision); RefillWait is fixed
Yield and is not mislabeled as Recover.

Accelerated callers use the same contract:

* `continuous_demo.shape_schedule` clones actual activation history, predicts
  entry at raw if starting inactive, and uses actual manager rates and packet
  delivery/rejection logic. Actual same-time guards and physical/financial
  admission remain in independent preflight/runtime checks.
* `demo_supervision.preflight_block` records `qp_activation` and
  `shaping_update`, reuses already guarded first ticks, and suspends shaping for
  certified Delay/Brake/Yield commands. Already committed commands after a raw
  guard remain pending and do not become online QP decisions.
* `demo_recovery._rate_admission` includes raw initialization/retained-limiter
  envelopes and a cloned pointwise forecast. The inactive human soft row is
  omitted only under a structured no-contact prefix contract over native
  samples/endpoints; raw H guard and original physical/two-ledger continuation
  remain. Zero force alone does not establish that contract.
* `recovery_study.seed_ordinary_yield` initializes the first guard-passing QP
  from its latest raw pair; its historical Stage3-policy comment does not mean
  the new Stage7 seed commands are asserted identical to accepted older seeds.
* The prescribed-force applied runner already imports this common
  `shape_schedule`; failed-problem artifacts now retain `soft_enabled` too.

Focused verification: `tests/test_stage7_shaping.py` covers both-channel entry,
new-packet in-mode clipping, same-tick idempotence, raw guard preemption,
Yield→Recover and Recover→Track, explicit Recover suspension/reactivation,
clone isolation, and accelerated/sequential filter parity. Existing contract
assertions were corrected where they encoded the old zero initialization or
shaping during a guard. Two financial-admission tests additionally cover a
definitely inactive port below stale shaped theta-H and an active zero-force
branch that must not be accepted as no contact.

Command from the worktree:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m pytest -q tests/test_stage7_shaping.py tests/test_dual_supervisor.py tests/test_recovery_supervisor.py tests/test_demo_supervision.py tests/test_demo_recovery.py
```

At implementation freeze: **114 passed in 0.35 s**. This is a discrete software
contract result. Full physical-scenario validation, source hashes and final
trajectory evidence are reported separately by the root agent.

## Guard-aware uncommitted proposals

The first unchanged Stage7 full attempt exposed an additional target-2 caller
bug: at actual source 25.810 s, a previously queued packet would become
available at 25.813 s and raise the raw H threshold to 0.001494167426 J. The
causal private prefix's H balance at that time was 0.001365915850 J. Therefore
the raw guard had priority before a prospective QP failure at 25.814 s; waiting
to check the guard only after constructing the entire proposal bypassed the
new dispatch contract. That failed attempt and its diagnostic are preserved.

`shape_schedule(..., with_raw=True)` now returns both the shaped stream and
latest known raw stream from queued packet deliveries. Before each private
nominal/zero-optimum/QP calculation, both main and prescribed-force proposal
planners compare provisional **settled** balances to that known raw pair,
E first. At a guard, the uncommitted proposal ends before the guarded tick.
Its returned `stop_before_raw_guard` record is administrative, not infeasibility.
The actual caller uses the returned command count, independently certifies the
prefix plus joint continuation, and commits only those previously unissued
commands. On the next actual tick, ordinary packet delivery and the actual
raw guard dispatch the verified current suffix. No guard/mode is forced, no
already committed queue is shortened, and the existing held delay and Brake
policy are unchanged. A guarded zero-length source proposal is an explicit
caller inconsistency rather than a fake clock advance or new QP.

Additional focused tests distinguish the raw packet rise from the slowly
shaped threshold and exercise both planners with H-only and simultaneous
E/H guards. They prove no future QP is called at/after the known guard and the
returned verified prefix stops at the correct node. The relevant 50-test set
passed in 0.24 s; actual native prefix/tail and restarted full-run evidence
are separately reported by the root agent. These are no claims about unknown
future packets or uniform asynchronous coverage.
