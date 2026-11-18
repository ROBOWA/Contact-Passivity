# Gate B: repaired late candidate window

Command from the accepted worktree:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage6_late_probe --out results/stage6_solver_20261118/gateB_late_window
```

This **candidate-only diagnostic** reconstructs actual past state from recorded
commands and past known forces, then executes three current solver/original-plant
fast-step proposals on isolated copies. It does not restore the manager packet
queue, verify a joint successor common tail, or splice an audited state into the
full demonstration. The separately rerun default scenario starts from its own
unchanged original state.

Driver: `kuka_table_sim/stage6_late_probe.py`, executed SHA256
`04885813ca4e77925763cc09ca22d929f8e667c0c7990ce62d234468268bcc22`.
No Stage 5 source or output was overwritten.

## Result

All **3/3** proposals pass original-plant fast-step verification, advancing from
`63.210000000210805` to `63.21300000021082 s`. No failure is reported.
The reconstruction again matches every recorded q/v boundary bitwise; maximum
past nominal request difference is `5.083933274363517e-11 Nm`. Total driver wall
time is **23.43075 s**.

| Prospective sample | Solver path | QP wall accounting | Tracking J |
|---|---|---:|---:|
| 63.210 s | legacy 30k nonconvergence, legacy 51,575-iteration success | 0.14642 s | 0.000610489194015001 |
| 63.211 s | legacy 30k nonconvergence, legacy 103,000-iteration success | 0.22247 s | 0.00004692610927452234 |
| 63.212 s | legacy 30k/300k nonconvergence, certified torque-only success in **2 iterations** | 0.55354 s total | 0.0007061707220328467 |

The final torque-only call itself takes **0.003791 s**, including a repeated
LP; its Level-2 portion is **0.002745 s**. These are measured offline costs,
not external deadlines or realtime capability.

For that repaired node:

* Level-1 optimum: `0.2634094279034453`.
* Unchanged lexicographic cost budget: `0.2634094379034453`.
* Returned weighted minimum slack: `0.26340943790345733`; budget error
  `1.20459e-14`, within the existing solver tolerance.
* Maximum hard/soft row violations: **0/0** in original units.
* Maximum torque-box numerical violation: `3.55382e-13 Nm`, below unchanged
  declared tolerance.
* The LP witness tracking cost `0.0007061770085608068` is higher than the
  returned `0.0007061707220328467`. The repair is not a feasible-LP-vertex
  fallback or a frozen slack split.

The two earlier successful prospective torques and their nominal torques are
**bit-identical** to frozen accepted-solver replays; max actual torque
comparison error is zero. Comparing the pre-addition legacy delta with
`returned_torque - nominal` differs by about `1e-15 Nm` only through floating
addition/subtraction. These old nodes were **unapplied proposals** in the
historical run. They are not evidence that historical physical motion after
63.210 s remains unchanged: that run instead dispatched Brake after rejection
of its later candidate. The uninterrupted repaired run must establish its own
trajectory and first differing applied step.

## Artifacts and scope

`summary.json` retains per-node rows, model/solver timings, complete recovery
optimality diagnostics, original-plant gate outcomes and archived-proposal
comparison. `problem_00/01/02` preserve complete current numerical inputs and
hard LP diagnostics. `legacy_torque_comparison.json` records the exact torque
identity check. `late_anchor.npz` is a reusable causal **diagnostic** physical/
controller/account snapshot, not a replacement initial condition for the main
run.

`forensic_known_program.json` is the accepted final scripted input history.
The three-step window does not cross the next missing reserve-packet delivery.
Past realized force is used only in past reconstruction; prospective force is
computed from the known script and candidate/current state, not future realized
plant measurements. Future conditional episodes in that forensic file do not
constitute arbitrary-input or full-supervisor continuation coverage.

The parent changed only the `demo_qp.py` module header text after this process
launched; its function AST and executable behavior stayed unchanged. Solver
and candidate behavior used here includes the new recovery only after both
original numerical attempts fail. The supplied PDF transcription and approved
terminal-Yield override remain the formulation source; no PDF bytes were
received locally.
