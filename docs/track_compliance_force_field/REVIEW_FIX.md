# Represented-command objective convention

Independent review identified that checkpoint1 stored the objective at raw
solver delta, but validated at represented torque minus represented nominal.
Those deltas need not be identical in floating point. Initial native examples
had differing deltas but scalar costs that rounded identically; that does not
establish a valid exact convention.

A deterministic native counterexample is now pinned in
`test_native_free_command_objective_matches_represented_torque`. It has nonzero
nominal and g, Level1 optimum zero, all slew bounds strictly interior (minimum
margin .147321754 Nm), and no actuator-projection/realization branch. With the
checkpoint1 producer, recorded cost is 1.3728816113516518e-5 while validation
recomputes 1.372881611351652e-5, a difference of 1.6940658945086007e-21. Exact
validation rejects this valid native candidate. The before-fix failed test and
the fixed source/fixture evidence are preserved in the behavior_pairs review_fix
directory and C logs. Its w=1 is a numerical regression fixture; actual behavior
pairs keep w=1000 and all default C field parameters.

`commanded_objective` centralizes evaluation using exactly represented command
minus represented nominal at producer, realization and validation. Raw solver
delta and raw solver objective remain separate diagnostic fields. Exact
identity comparisons, solver/physical tolerances, Level1 budget and protections
are unchanged.

A native continuity test actually commits the complete certified Delay/Brake/
Yield route and then dispatches a Recover command after the real
RecoverCircularForceController replacement. The config survives serialization,
private transaction, public commit and replacement. The Stage9 runtime executes
fixed Yield through its certified queue with the retained original controller;
it does not replace that controller with the isolated FixedYield adapter.
The existing Recover config-copy implementation already handles this path.

The subsequent study is limited to S4 oblique and S3 normal ON/OFF pairs, with
hash-verified copies of their respective A inputs, original slow input envelope,
current acceptance policies, unchanged banks and a 2 s nominal observation.
Source is locally committed before the runner freezes hashes. At most two
workers run, each with a 900 s timeout. Successfully committed augmented states
are frozen for at most three later affine feasible-range diagnostics; rejected
proposals remain distinct from actual motion.
