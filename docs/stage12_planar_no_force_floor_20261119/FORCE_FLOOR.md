# Opt-in Track lower-force removal

The new mode sets `DemoConfig.Track_force_low_N=None`. The legacy main-demo
default remains6N; the generic `FastLimits` default remains5N. Zero and None
are distinct: zero retains nonnegative-force rows, while None omits the
restriction entirely. The15N upper bound and all other geometry, joint,
actuator/slew, energy-prefix and native-contact checks are unchanged.

`FastReplay.hard_values` omits both `force_lower_N` and
`force_endpoint_lower_N` when the bound is None. That same function supplies
the independent native replay rejection and finite-difference affine/QP
rows. A four-native-step fast tick therefore removes exactly eight lower
rows, without an alternate verifier tolerance or force estimate.

`continuous_demo.plan_prefix` propagates None to both the approximate
predictor and original-plant verifier **only in Track**. Recover and fixed
Brake/Yield continue using the original0N bounds, verified contact approach,
normal-force ramp and capture admission. The10N nominal objective remains.
The Track onset/full-tank/dwell/payment policy is unchanged.

`ContinuationCache` includes the complete configuration in its cache key.
For a disabled-Track-floor certificate it also uses a None-bound prefix
replay, even for an empty prefix, and passes that replay into
`RouteIdentity.capture` and `certify_route`. The identity hashes its exact
prefix limits. The attached common Brake/Yield replay keeps its original
limits, and changed live limits invalidate boundary coverage. A certificate
from the former policy is therefore not silently reused for the new option.

Generic actual Track qualification and Stage9/Stage11 saved-data audits use
the same optional predicate. Their physical metrics explicitly record
`Track_force_lower_bound_N=null`, enabled=false and margin=null. A true
optional-floor check means this condition is disabled, not that actual Fn
stayed above6N. Actual force/contact counts must be measured separately.

## Focused evidence

Executed in the research worktree with the existing Python environment:

```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 \
  /Users/carl/code/contactPassivity/.venv/bin/python -m pytest -q \
  tests/test_stage12_force_floor.py tests/test_stage9_study.py \
  tests/test_stage7_inactive_port.py tests/test_stage11_gravity_routes.py \
  tests/test_recovery_certificate.py tests/test_dual_fast_step.py
```

Result: **75 passed in28.00s**, including four new tests:

1. Legacy defaults/optional predicate and upper15N unchanged.
2. A declared free-space native component produces Fn below6N. The6N replay
   rejects it; None accepts the **identical** native physical trace. The FD
   affine matrices/upper vectors/tolerances for every retained row are
   byte-identical. A16N injected force still fails the upper row.
3. Both Track predictor/verifier receive None; Recover retains0N, with no
   change to the source physical state during this proposal-only test.
4. The None and0 prefix identities differ; a None Track cache certificate
   retains an unchanged0N common terminal policy, and changing its live
   prefix limit invalidates coverage.

Supplementary saved-reader regressions:
`python -m pytest -q tests/test_stage9_evidence.py tests/test_stage11_evidence.py`
also pass **41/41 in.12s**.

The free-space fixture is explicitly constructed by small IK displacement
and zero velocity for a **unit test**, not relabeled as a continuous Stage11
or Stage12 mission. Applied Stage12 trial evidence comes from the separately
admitted runner, its native logs, actual guard events and independent audit.

Changed generic files: dual_fast_step.py, continuous_demo.py,
stage9_study.py, stage9_evidence.py, stage11_evidence.py and the None-safe
historical margin reader stage6_evidence.py. Prior generated artifacts are
untouched. Unrelated frozen sensor-stress fixtures keep their explicit old
settings and are not called by this Stage12 experiment.
