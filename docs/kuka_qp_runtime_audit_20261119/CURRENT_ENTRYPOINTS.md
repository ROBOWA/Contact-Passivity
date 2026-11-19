# Normal current Stage12/Stage13 entry points

The normal current entry points explicitly select **no positive Track force
floor** and **no supplemental WORLD TCP-speed acceptance gate**. They preserve
the10N tracking objective,15N ceiling, actual actuator/slew, joint/workspace,
ledger and continuation checks. Speed telemetry remains. No legacy artifact
or generic`DemoConfig`default is changed.

From the research worktree, using the configured Python:

```sh
# Normal Stage12 planar component: both supplemental lower/speed gates disabled.
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage12_study --out results/NEW_stage12_current

# Normal Stage13 case using an existing read-only geometry/input plan, NEW output.
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage13_study --case S4_D1 --out results/NEW_stage13_current

# Explicit historical TCP0.2m/s enabled, while keeping the current no-force-floor policy.
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage12_study --out results/NEW_stage12_speed_on --tcp-speed-policy old-enabled
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage13_study --case S4_D1 --out results/NEW_stage13_speed_on --tcp-speed-policy old-enabled

# Both historical acceptance options, if a comparison specifically requires them.
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.stage13_study --case S4_D1 --out results/NEW_stage13_both_old --tcp-speed-policy old-enabled --keep-track-floor
```

`--tcp-speed-policy disabled` explicitly spells the default. `--keep-track-floor`
is independent and explicitly restores6N. Use unique NEW outputs; Stage13
`--out`overrides the plan's case output path without editing the plan or accepted
artifacts. Config values and the actual CLI are saved in invocation metadata.

This is a current-code policy selection, not a claim that a new gravity-settled
component is byte-identical to every historical legacy-accounting scenario.
To reproduce exact historical source/physics artifacts, use their frozen package
and recorded configuration. An old JSON without the new speed field must choose
`old-enabled`when invoking these current entry points. Generic historical
`DemoConfig.tool_speed_m_s=.2`remains available; Stage12`PlanarConfig`and inherited
Stage13`GridConfig`now intentionally defaultNone. New prepared Stage13 plans
record this intended policy; existing plans are unchanged.
