# Independent hand calibration (finite simulation)

Source baseline: a36032b53ac404fe3662c56741aa28010867140f. Runner:
`python -m kuka_table_sim.demo_hand_calibration --out results/demo_hand_calibration-NEW`
Tests: `python -m pytest -q tests/test_demo_hand_calibration.py` (3 passed).

These are independent clones of the same actual on-circle state after 12 s.
The nominal torque controller is unchanged. Physical human force, joint
actuation and both ledgers are executed and logged. QP corrections are
isolated proposals sampled every 20 ms; corrections larger than 0.01 Nm
have a fresh nonlinear successor Brake/Yield plan checked. They are **not
applied** to the nominal trajectory. This calibrates candidate visibility
and physical work; it does not establish the eventual filtered demo result.

The common configuration is Ec0=20 J, Emin=1 J, BH0/target=0.0023 J,
human upper cap=0.01 J, etaH=0.00005 J, etaE=0.001 J,
HOCBF lambda1=lambda2=4 /s. No robot/controller gains were changed.
Each hand has a 0.1 s smooth ramp, 0.4 s hold, 0.1 s release.
Its prescribed anchor starts 10 mm opposite the current link5 material-point
velocity and moves at that frozen velocity; the active displacement is
limited to velocity times 0.6 s. It does not use future realized forces or
track the future actual point. The known point is link5, local (0,0.04,0.12) m.
The on-robot spring/damper force is K(x_anchor-x_point)+D(v_anchor-v_point).
The only episode intensity differences are K,D below. Activity is the
independent window, including zero-force ramp endpoints, not a pH test.

Results are in `results/demo_hand_calibration_20261118_probe2/`.

| Episode | K N/m; D Ns/m | Proposals >0.01 Nm | Peak correction Nm | Guard / actually executed suffix | Signed human work mJ |
|---|---:|---:|---:|---|---:|
| weak | 4; 0.5 | 0/30 | 0 | no guard, 0.6 s nominal probe | 0.303291 |
| medium | 24; 3 | 18/30 | 0.301116 | no guard, 0.6 s nominal probe | 1.806803 |
| strong | 40; 5 | 17/19 | 0.301963 | H guard at 0.379 s; 201 verified Brake/Yield steps | 2.167486 |

Medium proposals intervene at 0.04–0.08 and 0.22–0.50 s; the longest sampled
span is 0.28 s, approximately 0.3 s at the 20 ms sampling resolution.
Strong proposals intervene from 0.04–0.36 s. Sampled common continuations
were feasible in 12/12 weak, 12/12 medium and 8/8 strong checks; all changed
candidate successor-tail checks passed. Raw paired reserves are sampled
every 50 ms in this calibration; this is not the final multirate harness.
QP theta here equals the current sampled raw reserve plus empirical margin;
no rate-limited shaping response is claimed by these candidate probes.

Medium ends with BH=0.0004931972 J. Strong spends 0.0020402303 J before
Brake. Its complete nominal-plus-Brake/Yield record has outgoing work
0.0022479665 J and incoming work 0.0000804805 J, hence the signed net above.
Strong BH minimum is 0.0000520335 J, final BH=0.0001325140 J; the incoming
work is real human input and is not hidden. Maximum ledger closure error
across all episodes is 1.18e-13 J. All account floors remain positive.
Brake may have positive pH and pays it; the common rollout's fixed Yield
uses the existing power check. No indefinite or arbitrary-user guarantee.

Each episode retains `physical_log.npz`, `proposals.json`, `reserves.json`
and `summary.json`. The failed qualitative first calibration is preserved
in `results/demo_hand_calibration_20261118_probe1/`: BH0=0.0018 J and
lambda1=lambda2=5 /s caused medium to guard at 0.497 s. Strong guarded at
0.292 s. This motivated the single targeted budget/row-coefficient revision
above, rather than controller-gain tuning or a long parameter sweep.
