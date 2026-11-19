# Why removing6N does not itself establish an H guard

This is saved-data/source diagnosis of independently applied Stage12 trials,
not a simulation or change to the nominal contact/recovery policy.

The matched prior-direction pair starts at the same reconstructed actual
Stage11 state60.879s, same controller memory, previous applied torque and
settled banks, with full8mJ H. Every initial NPZ array, compiled native model
and installed input-program byte is identical. Limits/certificates deliberately
differ by the Track lower option. The same planar Kelvin-Voigt input begins
61.181s; after trajectories diverge, the *realized* forces need not match.

| Actual observation | Lower OFF | Legacy6N |
|---|---:|---:|
| First applied torque difference |61.296s|61.296s|
| First q/qd/point-force/pH difference |61.29625s|61.29625s|
| First fallback dispatch |61.319s|61.779s|
| Actual Track Fn minimum before fallback |4.104628N|6.019955N|
| Actual Track below legacy6N |21ms|0|
| H minimum |7.372137mJ|3.494536mJ|
| Gross positive outgoing human work |.627863mJ|4.505464mJ|
| H raw guard |not observed|not observed|

The OFF case passes the disabled6N restriction:84 native samples actually
run below6N. Its next blocker is **different**. ForceControlConfig declares
`deficit_threshold=1N`, `deficit_fraction=.5`, `deficit_samples=10`
([force_control.py](../../kuka_table_sim/force_control.py):143–145). At10N target,
ten consecutive controller force deficits>5N enter SEARCH (lines397–405).
CircularForceController's original uninterrupted-contact task envelope then
raises once its phase is no longer SLIDE
([circular_reference.py](../../kuka_table_sim/circular_reference.py):69–72).
The runtime catches this failed nominal-reference proposal and executes its
previously verified continuation. It is neither hard-QP infeasibility nor a
new solved-QP native constraint rejection, despite a generic framework event
label `qp_solved_rejected`.

At the OFF case's61.319s dispatch, physical native Fn is still about4.10N.
All1,760 pre-stop Track native samples have Fn>.001N: actual contact remains
positive for the entire.440s Track prefix. Native Fn first falls below5N at
61.309s; it first reaches the declared no-positive-contact predicate
Fn<=.001N at61.369s, **after Brake starts**. Thus the61.319s task-domain abort
must not be called a demonstrated physical contact loss. The independently
compensated controller FT signal is not separately logged here. Its path uses
one time-aligned sample with supported-tool inertia/gravity correction
(force_control.py:438–450; ft_sensor.py:101–119), not a low-pass force filter.
Native<5N timing is consistent with the ten-update predicate, but is not a
fabricated readout of its exact unlogged compensated samples.

In the legacy6N case the QP instead maintains Fn near6.02N for substantially
longer. At actual61.779s, future candidate61.788s fails the original-model
`force_endpoint_lower_N:3` row by.000233642N versus unchanged1e−7N tolerance.
That candidate is not applied. The valid stored backup dispatches. This is the
distinct solved-candidate native-verifier rejection the OFF option removes.

The separate stronger-inward planar direction(-.7071,+.7071,0) at the same
source phase extends active Track duration to.208s and spends more H (minimum
6.801136mJ), but a future nominal-reference contact-quality failure61.397s
causes fallback from61.389s while actual native Fn is still4.925238N. This is
an early rejection of a proposed future prefix, not proof that the actual
controller had already completed ten deficient updates at the dispatch time.

Horizontal human force does not imply horizontal robot motion or unchanged
task normal contact. The proximal link's joint coupling, nominal force loop,
QP and actuator realization jointly determine the task force. All these
trials have exactly zero measured human force projection on the table normal;
positive contact, motion and human work are audited separately. These finite
negative cases establish a tested controller-policy limitation, not physical
impossibility or a reason to relax guards/limits. Later phase variants, if
run, must be identified as different actual initial state/geometry/budget.

Numeric sources: `prior120_floor_comparison.json`, each actual case's
`independent_stage12_audit.json` and raw `attempts.json`; the matched figure is
`prior120_matched_floor_comparison.png`. New audit classification separates a
nominal-reference domain failure from a solved-candidate native rejection.
