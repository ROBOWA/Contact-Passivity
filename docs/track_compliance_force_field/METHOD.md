# C force-field velocity compliance, checkpoint 1

C owns compliance and task recovery under the existing energy accounting.
Original baseline: `6b62dceb57038b110c29d8154105f8b19ead8207`.
Integrated A checkpoint: `7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96`, by
fast-forward on `track/compliance`. No other worktree is modified.

The new behavior is explicitly opt-in. `ForceObservation` contains current
human-ON-robot force in world coordinates, sample time/provenance, and the
contacted body/local material point. `force_field.velocity_field` consumes that
contract and `ForceFieldConfig`; it has no K, D, anchor, rest position, future
input, table-plane or TCP argument. Its simulator adapter currently supplies
`simulated_current_force`, taken from the first/current sample of the nominal
replay, before linearization/optimization. This is a synthetic observation, not
a validated physical FT estimate. The predictor and existing human HOCBF still
use their spring-hand/contact models. The whole controller is not model-free
or identifiable from FT alone.

For r=norm(fH), u=clip((r-.1)/(.9),0,1), a=u^3(10-15u+6u^2):

```
gamma(r) = a * .04 * tanh(.01*r/.04) / r     (zero at r=0)
vY       = gamma(r) * fH
w_eff    = 1000 * a
JY       = .5*w_eff*||vH0_plus + GH*delta_tau - vY||^2
```

The target and effective cost enter smoothly above a 0.1 N deadband, attaining
full activation at 1 N. Target norm is bounded by .04 m/s. This is reference
shaping and adds no hard speed gate. Disabled, zero gain/weight or force inside
the deadband removes the entire cost; it does not impose zero-velocity damping.
The default configuration is disabled and uses the original nominal shortcut.

`FastReplay` already samples the material point after each native integration
endpoint. It now exposes that endpoint velocity for the opt-in path, distinct
from the last `human_v` substep START. The existing center and seven central
torque pairs provide GH directly from endpoint point velocities; no extra
fifteen physics replays are added. Independent tests use a smaller FD stencil
and independently reconstruct the point Jacobian at the saved final state on
link4 and link5. The prediction includes contact/hand-model effects and is a
local approximation, not a finite-displacement guarantee.

`tracking_objective` centralizes the existing torque/TCP correction penalty H0
and the new material-point term:

```
H = H0 + w_eff * GH.T @ GH
g = w_eff * GH.T @ (vH0_plus - vY)
c = .5*w_eff*||vH0_plus-vY||^2
```

Level1 still minimizes the same normalized human/controller shaping slacks
subject to exactly the original hard rows. Level2 minimizes .5*d'Hd+g'd under
the identical Level1 budget. Whitening passes B.T@g/objective_scale. Both OSQP
and exact torque-only recovery use this objective. Recovery's gradient is
z+qz, stationarity z+qz+A'lambda=0, and dual bound
-.5*||qz+A'lambda||^2-b'lambda. Original-unit primal and optimality checks remain.
The optional constant is used for physical objective diagnostics, not solving.

Post-review convention: every executed objective is evaluated at represented
commanded torque minus represented nominal through `commanded_objective`.
Raw solver delta/objective remain separate diagnostics. See REVIEW_FIX.md for
the native one-ULP counterexample and unchanged exact validation checks.

An active field disables nominal-feasibility shortcuts, including long queues
at a future activation sample. Active solved points use candidate dispatch even
when the resulting correction happens to be zero. Actuator realization
reassembles and evaluates the same shifted objective and retains all original
tolerances. Saved-QP serialization/replay carries g. Rejected proposals never
enter actual work accounting.

Canonical saved objective records bind configuration, current observation,
body/local point, source snapshot, processed nominal torque, H0, GH, endpoint
intercept, H/g/constant and executed objective. Records enter the continuation
cache key, immutable certificate proof binding and coverage payload. Native
certification checks their current-force contract. Closed runtime independently
resamples current force, rebuilds the saved objective, checks the causal nominal
and exact certified physical/account trace, and rejects stale configuration,
sample, point, objective, proof replacement or active nominal dispatch.
It reuses the sealed predictor map rather than recomputing fifteen replays in
the execution transaction. This is deterministic in-process proof storage,
not a cryptographic trust boundary for arbitrary externally supplied proofs.

The behavior config also follows existing no-human Recover controller copies.
Account-only rebase preserves inactive records with newly settled snapshot
identities; an active-field prefix requires fresh optimization, since the old
Level1 witness need not survive a changed bank. Paid-Recover policy and the
estimator are not redesigned by this checkpoint.

`stage13_study --c-force-field --c-full-3d --c-direction X Y Z` selects the C
behavior and full-3D fixture. `--c-full-3d` alone supplies the matched OFF arm.
Both C options enable A's contact governor and native upper advisory, and
require disabled supplemental TCP speed and positive Track force-floor gates.
The affine 15 N rows remain; native 15 N is advisory under A's policy. No
stronger native force bound is claimed. Both actual credits remain zero and
signed gravity settlement is unchanged.

The separate `full3d_input` builder uses isotropic 3D K/D simulation matrices
and the declared world direction, with no planar projection. Historical
Stage13 inputs still use the original planar builder by default. Matched ON/OFF
means the same input law, source state/history, banks and policies; a state-
dependent spring law does not imply identical realized force trajectories.

Validation artifacts live under `results/track-compliance/outputs/force_field_v1/`;
logs are in `results/track-compliance/logs/`. `COMMIT.json` binds final archived
modules and tests to exact Git blobs. Per-run provenance records both execution
HEAD and all module hashes, including precommit execution. Inherited historical
`source_base_commit` summary fields are not the executing C commit. Read the
explicit code binding and frozen-source hashes instead.

The small native smoke exercises certified execution and fallback, not task
completion or visible yielding. Level1 and true constraints can prevent a
finite Level2 weight from changing the motion. The next review should inspect
the field residual, shaping optimum/slacks, active hard rows and backup failure
at matched states before changing weights. Priorities, raw guards, reserve
margins, accounting and physical limits must remain fixed.
