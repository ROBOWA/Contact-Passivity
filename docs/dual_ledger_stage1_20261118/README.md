# 2026-11-18 increment 1: actual physical power and dual energy ledgers

Stage 1 is implemented and tested through the supported package entry point
`python -m kuka_table_sim.dual_ledger_study`. It measures the existing KUKA iiwa
14 nominal controller and settles two ledgers. It does **not** select torque,
implement a passivity filter, or provide QP/Brake/Yield behavior.

## Baseline and normative source

- Base: `f4dec6e8a03241150cdc4c3bf516d9c92cf9f66c`, the actual local `main`
  when work began, rather than the older SHA mentioned in the root README.
- Branch: `research/kuka-dual-ledger-stage1-20261118`.
- Worktree: `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
- The main checkout's modified workflow JSON and untracked uncertainty-v2
  experiment were preserved. Older research worktrees were not changed.
- Normative source: the user's transcribed equations 1–8, Sections 2–3, from
  the revised nine-page `Contact_Model_Aware_Passivation_Formulation.pdf`,
  dated 18 November 2026. That exact PDF was not found locally. Existing
  13/18-page uncertainty documents are different sources and were not substituted.
- The actual existing reference is periodic **out-and-back** wiping, not a
  circle: 0.10 m strokes, 0.05 m/s peak reference speed, 10 N normal objective.
  This increment reproduces it without altering the controller or task references.

## Interfaces and physical meanings

`dual_ledger.py` adds `LedgerConfig`, `DualLedger`, `KnownHumanForce`, and
`DualLedgerObserver`. `Simulation.power_observer` is an optional pre/post hook;
the default legacy paths are unchanged. Older snapshot-created simulations
without this new optional attribute remain supported.

Each physics sample copies `q,v` after `mj_step1`. After `mj_step2`, forces,
`qacc`, and actuator outputs still describe that same evaluation. The observer
uses the saved velocity, not the already integrated `qvel`. Quadrature is the
same float64 left rectangle at every 0.25 ms physics step for all channels.

The actuator channel is **`data.qfrc_actuator @ v`**, including the actual
gravity/Coriolis compensation applied by the controller. Requested raw torque,
held `ctrl`, and actual joint torque are stored separately. The scene verifies
seven unit-gear, unit-gain, bias-free joint torque motors; no transmission
conversion is needed. The original controller amplitude-clips torque and native
MuJoCo also clips ctrl; the baseline has **no slew limiter**. Neither passive
joint force, solver contact/stabilization force nor external force is relabeled
as actuator power.

`KnownHumanForce` reuses the existing `HumanPort` at a body-fixed material point.
It evaluates the world point and translational Jacobian at the actual body pose,
applies the known world force through `mj_applyFT`, and checks
`f_H @ (J_H v) == qfrc_applied @ v`. The outgoing sign is
`p_H = -f_H @ (J_H v)`. The callable interface
`force_fn(t, world_point, world_velocity)` is suitable for a later scripted
spring-damper anchor. Unmetered external channels are rejected, not assigned to BH.
The task meter uses the distinct actual tool/table contact point and includes
contact moments when present. The inactive human channel is exactly zero.

The ledgers implement

```
b_E = E_c - E_min
E_c_dot = c_T + c_R - P_a - o_E
B_H_dot = -p_H - o_H
```

Credits are checked against supplied nonnegative dissipation lower bounds.
This native-contact study takes **c_T=c_R=0**. Native contact forces/work are
measured, but native soft-contact storage `S_T` and dissipation `D_T` have not
been independently separated/certified. They are explicitly marked unknown
(NaN in the raw NPZ), not estimated from friction, residuals or `-P_task`.
Zero task credit is the conservative documented choice allowed by Stage 1.
No nominal prediction or model mismatch is settled in BH.

Optional upper caps discard only positive excess and log the discarded joules
and equivalent spill rate; there is **no lower clipping or resetting**. A ledger
may go below its floor if a caller supplies inadmissible work: Stage 1 records
this rather than pretending to enforce a floor. Defaults are Ec0=50 J,
Emin=1 J, BH0=0.05 J, no Ec upper cap and BH upper cap=0.1 J.

`paid_refill(delta_J, termination_reserve_J=...)` is an atomic ledger-level
transfer `(b_E,B_H)->(b_E-delta,B_H+delta)`, rejecting insufficient reserve or
upper-cap room. It is unit-tested but never automatically invoked. No-human
dwell, terminal reserve selection, and state transitions belong to later stages.

## Nominal and mild-mismatch evidence

The repeatable 36 s study executes the untouched baseline, matched observer,
and mild-mismatch observer. All three have the same SHA256 over every integrated
`qpos`, `qvel`, and held `ctrl`. Thus the measurement/predictor paths do not
change the plant trajectory or limiting-cycle performance.

The separate existing `TaskModel` clone is evaluated at the actual state/input
once per 1 ms control interval. Only its normal-contact positive-format
`pair_solref[tip_tabletop,0]` changes: **0.020 to 0.021 s (+5%)**; damping ratio,
friction, actual plant and controller are unchanged. Clone parameter hashes are
recomputed after this modification. This is a contact-predictor calibration
pilot; it is not a closed-loop controller comparison.

| Quantity | Matched | Mild predictor mismatch |
|---|---:|---:|
| Complete out-and-back cycles | 3 | 3 |
| WIPE normal force RMS error | 0.0220542 N | identical |
| WIPE tangential x/y position RMS error | 0.00224307 m | identical |
| Same-state normal force prediction RMS error | 0 N | 0.214652 N |
| Same-state force-vector peak error | 0 N | 0.247610 N |
| Ec cycle-averaged slope, excluding first cycle | -0.08841095 J/s | identical |
| Ec initial / final / minimum over whole run | 50 / 62.52195964 / 50 J | identical |
| b_E minimum | 49 J | identical |
| BH initial / final / minimum | 0.05 / 0.05 / 0.05 J | identical |

The whole-run Ec **increases** because the initial downward approach releases
gravitational storage and actual net actuator work is -12.52195964 J. This is
not a refill or hidden source. Do not confuse it with the negative slope at
equal phase of each completed wiping cycle:

| Cycle | Actual time window, s | Ec change, J | Average slope, J/s |
|---|---|---:|---:|
| 1 | 8.705–16.206 | -0.69676819 | -0.09289004 |
| 2 | 16.206–23.705 | -0.66311101 | -0.08842659 |
| 3 | 23.705–31.205 | -0.66296478 | -0.08839530 |

BH has exactly zero work and zero cycle-to-cycle change. Since no task credit
uses the approximate model, a predictor-only mismatch appropriately leaves the
ledger slopes unchanged. The calibration error is observable and is not human work.

Two deterministic 20 ms prescribed-force regressions start from the same 12 s
nominal wiping state. A constant 1 N force is applied at `link5`, local
`(0,0.04,0.12)` m, aligned/opposed to its initial actual point velocity:

| Force case | Outgoing human work | BH initial -> final |
|---|---:|---|
| Opposing motion | +0.00013822736 J | 0.05 -> 0.04986177264 J |
| Assisting motion | -0.00016096122 J | 0.05 -> 0.05016096122 J |

These are deterministic known-force checks, not the later main spring-damper
hand demonstration or a force-envelope sweep.

## Closure, tolerances and limitations

- Ledger closure maximum: **1.585e-12 J**, tolerance 1e-9 J.
- Instantaneous robot dynamics/power residual: **2.22e-15 W**, tolerance 1e-7 W.
- Measured task power versus generalized constraint power: **4.72e-16 W**,
  tolerance 1e-7 W; no unexpected contacts.
- Robot kinetic+gravity storage versus measured actuator, task, human and
  passive work: **0.00100429 J** maximum discrete residual over 36 s,
  declared tolerance **0.020 J**. The 12 s smoke test separately uses a 0.005 J
  tested integration envelope. These are numerical test bounds, not uniform proofs.
- Measured task contact work is -2.35809823 J; passive work and both credits
  are zero. Physical joint viscous damping is zero in this scene.

The logged robot storage uses the actual mass matrix and gravity potential
relative to the fixed floor height -0.55 m. Its endpoint is reconstructed on
separate `MjData`, never by refreshing the plant FT/contact state. Native task
contact storage/dissipation remain unresolved, so this is **not** a certification
of composite `S_robot+S_T`, contact passivity or the full storage inequality.
No continuous invariance, recursive feasibility, realtime, human safety, or
Brake/Yield guarantee is claimed. Full-filter floor protection is not implemented.

## Reproduction and artifacts

Use the existing environment from this worktree. Every run requires a NEW
output directory; existing evidence is never overwritten.

```sh
cd /Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m pytest -q tests/test_dual_ledger_stage1.py
$PY -m pytest -q
$PY -m kuka_table_sim.dual_ledger_study smoke --out results/dual-ledger-smoke-NEW
$PY -m kuka_table_sim.dual_ledger_study study --out results/dual-ledger-study-NEW
```

The executed runs are `results/dual-ledger-stage1-smoke-v2-20261118/` and
`results/dual-ledger-stage1-study-20261118/`. The earlier failed smoke prefix
is retained separately; its report attempted to measure normal-position error
where the force controller deliberately has no z-position reference. Metrics now
explicitly use the x/y tangential objective.

Final validation: **16 focused tests passed in 6.53 s**, and the **full existing
plus new suite passed 113 tests in 86.06 s**. Smoke and study both returned
`passed=true`. Exact executed commands and captured output are in `validation.txt`;
the compact machine-readable result is `evidence.json` and data hashes are in
`artifacts.json`. Tests cover inactive/assisting/opposing known-force power,
non-EE Jacobians, actual/requested saturation power, upper spill, no floor clip,
paid transfer, native observer isolation, discrete closure and predictor isolation.

Each matched/mismatch folder has `physical_ledger.npz` (all 144,000 physics
samples, float64), `ledger.csv` (1 ms compact view, 17 significant digits),
`baseline_recorder.npz` (existing recorder at control-rate export),
`profiles.png`, and `summary.json`. Prediction fields are NaN on unsampled
substeps; their stride is explicit. `summary.json` includes exact cycle windows,
work, balances, numerical residuals and pass/fail checks. Raw data are retained
locally under ignored `results/`; compact committed evidence and plots accompany
this document. The source, configuration and runner recreate all data.

## Handoff: stop at Stage 1

The user's later-stage contract is recorded, not implemented: exhaustion of the
controller termination reserve, or inability to pay a human refill while
preserving that reserve, must use Brake then the **same fixed compliant Yield
torque policy** as ordinary human-budget exhaustion, but terminal Yield must
latch permanently with no refill/rejoin. Both Yield variants must be tested for
backdrivability and outgoing `p_H<=0` up to a named tolerance while protecting
both floors within a declared deterministic contact envelope. Main hand-anchor
demonstrations, QP activation/third-push guard behavior, genuine QP rejection,
direct wrench sweeps and asynchronous joule margins are deferred to supervisor-
authorized later increments. No Stage 2 work starts here.
