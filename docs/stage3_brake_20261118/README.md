# Common actual-dynamics Brake and paired reserves

This component supplies one finite, reproducible Brake → fixed-Yield policy
and its **paired** controller/human prefix reserves. It does not select modes,
implement a QP, recharge, or establish an indefinite backup theorem. The parent
Stage 3 supervisor owns integration and destination latching.

## Exact long probe

`kuka_table_sim/common_brake_probe.py` warms the unchanged Stage 2 circle for
12 s without human contact, then captures the actual physical state, previous
applied torque, settled ledgers and task phase. Initial ledger configuration is
Ec=20 J, Emin=1 J, BH=0.05 J, upper caps 20/0.1 J. At the captured entry the
actual balances are **Ec=18.621133646045 J, BH=0.05 J**. No in-run tank reset,
floor clipping, imposed velocity, pose teleport or energy source is used.

The isolated probe starts an already-active scripted hand at this snapshot;
the preceding 12 s warmup did not contain that hand. At the known material point
`link5`, body-local `(0,0.04,0.12)` m, let `e` be the normalized actual entry
point velocity. The isotropic hand has K=40 N/m and D=5 Ns/m, with anchor
initially `x_entry - 0.005 e`. A C2 quintic moves it to
`x_entry - 0.015 e` during relative time 0.4–0.8 s. Its quintic activity window
has scripted start −1 s, ramp 0.2 s, hold 2.4 s: it is fully active at entry,
releases over relative time 1.6–1.8 s and is exactly zero afterward. The final
0.781 s checks quiet settling. Peak applied human force is 0.640950001 N.

The same replay first propagates one unavoidable held command (1 ms), then an
80 ms joint C2 quintic using actual q, qdot and a dynamically consistent qdd.
Its endpoint is near stop, with a 1 mm/s **reference** material-point velocity
aligned with current human force when active (zero target when inactive).
Inverse dynamics and joint feedback generate requested torque; the reference
is never installed as physical motion. Requested torque passes the same actual
amplitude/slew intersection before native integration. A supplied pending
command queue replaces the default one held step and is propagated first.

The attached 2.5 s segment uses the shared, fixed policy from
`compliant_yield.py`: `pi_Y = qfrc_bias - (20/s) M(q) qdot`, with the identical
motor processing. No posture spring, QP or latch-dependent policy is present.
**First pi_Y command is strict Yield**, at relative 0.081 s, rather than being
hidden within Brake. Its actual handoff joint speed is 0.003971907 rad/s and
material-point speed 0.001142962 m/s. There are 2581 fast commands and 10324
native 0.25 ms power samples; final relative time is 2.581 s. Task phase is
frozen during this rollout; fixed Yield may unload task contact.

## Signed work, reserves and finite checks

Actual applied torque and pre-integration velocity settle `Pa=tau_a^T v` and
outgoing `pH=-fH^T JH v`. This probe uses zero dissipation credits because native
task-contact dissipation has not been certified. For the **same chosen
trajectory**, `dE(s)=integral(Pa+oE)dt`, `dH(s)=integral(pH+oH)dt`, and
`Ri=max(0,max_s di(s))`, including delay, Brake, Yield and every native prefix.
Optional upper spill is physical ledger bookkeeping, not lower clipping;
measured spill is zero in this run.

| Quantity | Controller E | Human H |
|---|---:|---:|
| Required maximum-prefix reserve | **0.015256866108 J** | **0.000179921578 J** |
| Terminal signed net debit | **−0.009490308190 J** | **−0.001998853398 J** |
| Final account | 18.630623954235 J | 0.051998853398 J |
| Minimum account | 18.605876779937 J | 0.049820078422 J |
| Physical lower floor | 1 J | 0 J |

Both accounts finish recharged, despite requiring positive initial reserves.
Terminal net work cannot replace the maximum of signed, nonmonotone prefixes.
The Brake/delay positive outgoing human work is 179.921578 µJ. From the **first
pi_Y command** through extra force, release and quiet settling, maximum positive
pH is **0 W** and `integral max(pH,0)dt` is **0 J**, against a named tolerance of
1e−7 W. Sampled raw Yield deflection is 5.588943 mm relative to its first Yield
point; this is **not** a same-entry hand-minus-coasting comparison.

Native prefix checks pass for both balances, actuator magnitude/slew, joint
position/speed, tool box/speed, task force and unexpected contact. Maximum
actual slew is 300 Nm/s; task force ranges 0–10.545559080 N, within the declared
Brake/Yield 0–15 N band. Track's 5 N lower force limit is not imposed in Yield.
Ledger closure is 7.11e−15 J. Closure validates consistent discrete settlement;
it does not certify an unmeasured contact storage/dissipation decomposition.

This is isolated **original-model simulation truth** (`normal_time_scale=1`),
not the intentionally mismatched QP predictor (`1.05`, normal solref 0.021
versus plant 0.020). It does not read future realized forces: the native model
and scripted hand generate their forces from each replayed state. The separate
predictor remains approximate; no long mismatched common-policy result is
claimed here. Model and entry SHA256 values are in `evidence.json`.

The tested claims are finite, deterministic and at 0.25 ms resolution. No
continuous invariance, arbitrary-user power sign, robust successor set,
asynchronous uniform margin, deadline or indefinite terminal certification is
proved. Wall time for this 2.581 s plan was **1.64972 s**, after **4.83539 s**
circle warmup on this run; these are measured offline timings, not realtime
claims. QP work and its watchdog are outside this probe.

## Reproduction and safe reuse

From the continuing worktree:

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.common_brake_probe --out results/brake-NEW
$PY -m pytest -q tests/test_common_brake.py
```

The CLI refuses an existing output directory. The executed CLI returned zero
with `feasible=true`, no first failure, and exactly the reserve/net values
above. Executed artifacts are in `results/stage3-brake-long-probe-final-20261118/`:
entry snapshot, full native trace, requested/actual commands, boundary
snapshots, summary and hashes. `evidence.json`, `artifacts.json` and
`validation.txt` here retain small reviewable copies. The focused common-Brake
tests originally passed **14 tests**; the original documentation/probe addition
ran the dedicated long probe, not the full repository suite. After the replay
handoff membership fix, the focused suite passed **16 tests in 6.01 s**.
`evidence.json:post_probe_membership_validation` records current source hashes
and this validation; top-level source hashes and `artifacts.json` retain the
original probe history. The original raw artifact hashes were reverified,
and that long probe was not rerun for the membership-only fix.

`CommonBrakeRollout.replay_tail(current_snapshot, commands, phases)` freshly
checks a stored suffix from the current actual state. It rejects a changed
fixed-Yield law output instead of blindly replaying old torques. Exact-prefix
reuse additionally requires identical model/hand/config and covered pending
commands (the pending queue is not part of the physical snapshot hash).
Remaining reserve must be recomputed as
`max(0,max_future(d_j-d_current))`: the original reserve can underestimate a
later debit following recharge. The remaining certified Yield horizon shrinks
as commands are consumed; it is never silently renewed. A failed/truncated
rollout is not a valid fallback.
