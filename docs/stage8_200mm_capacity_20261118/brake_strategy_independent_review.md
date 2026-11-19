# Independent review: optional fixed damping Brake

The new named `BrakeConfig.strategy='yield_damping'` is an explicit strategy
exception for a fresh C8 experiment. It does not reclassify the completed
quintic C8 attempt, whose strong interaction used a verified fallback rather
than a raw human guard.

The production branch requests the **same existing**
`requested_yield_torque = bias(q,v) - 20 M(q)v` during Brake and subsequent
Yield. It adds no posture spring, gain change, imposed velocity/pose, account
reset or reimbursement. All queued/held commands execute first; each requested
command still passes the existing amplitude/slew intersection and original-
plant native replay. Both ledgers settle actual torque and human work on the
same trajectory. Existing joint/tool/force limits, physical zero floors and
the unchanged empirical margins remain effective.

The selected finite Brake must end with maximum joint speed at most
**0.03 rad/s**, and the new branch explicitly checks outgoing human power at
the entry state against **1e-7 W** before verifying the entire attached fixed
Yield. Positive work before strict Yield is Brake work and remains charged to
the human ledger. The fixed damping law itself is not a universal power-sign
theorem. Native replay of a stored tail checks the first Yield power sample at
the same entry q/v/time, so it retains the finite entry-power gate.

`RouteIdentity` binds the strategy automatically through `asdict(BrakeConfig)`.
The cache key also contains `repr(DemoConfig)`, including the selected strategy.
New history rows and every candidate now record their strategy, and accepted
rows record the certificate configuration SHA256. The independent reader
reconstructs that hash from strategy, duration, fixed Yield, limits and timing;
it permits only the declared five durations **80/120/160/240/320 ms**.

Default `joint_quintic` algebra remains unchanged. An independent short native
regression against Git `487f11bb87f604a2de3cf6184432adf11e7e0e32` produced
**161 bit-identical actual and requested commands, 644 bit-identical native
rows (all trace fields), and bit-identical paired reserves**. Both old and new
default policies were feasible. Evidence:
`results/stage8_200mm_capacity_20261118/strategy_legacy_parity/summary.json`.
This is a component test from a saved actual on-cycle state, not a rerun or
state insertion into the old main demonstration.

Independent capacity/reader tests: **17 passed in 0.87 s**. They retain original
initial Ec=4 J/bE=3 J/BH=4.2 mJ, reject mislabeled or missing strategy proofs,
check that the independent configuration hash equals actual `RouteIdentity`,
and preserve historical default records without rewriting them. The reader
still requires a genuine raw H guard, paid Recover, a fresh E guard from Track,
and no candidate-failure fallback for full-sequence acceptance. Successful
finite physical/ledger evidence alone cannot satisfy that status.

No uniform uncertainty, intersample, recursive-feasibility, realtime, arbitrary-
input, operator-safety or hardware claim is made. A fresh full run and its
actual native evidence remain necessary for the optional strategy.
