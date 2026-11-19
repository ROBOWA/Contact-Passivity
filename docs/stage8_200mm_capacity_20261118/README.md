**FINAL: PASS for the authorized one-lap finite 200 mm scenario. See [RESULTS.md](RESULTS.md) for the actual event tape, limits, video and commands.**

# Exact 200 mm wiping: retained-energy capacity scenario

Base checkpoint487f11b preserves all prior200 mm geometry, recovery/Brake
regressions and original3 J-cap failures. This is a separate configuration.
Admission remains bE=3.0 J (Ec=4 J,Emin=1 J),BH=.0042 J. Only the upper
controller available capacity becomes8 J (absoluteEc cap9 J); human cap.006 J,
allphysicalfloors/limits/forceprofiles/gains/reservemargins remain unchanged.
No mid-run assignment, injection or artificial drain is authorized.

Saved native work sizes the capacity chronologically. With x0=0 and prefix
controller net credit x (credits minus actuator work and paid transfers),
D=max(previousx)-x, b(C)=min(3+x,C-D). On the measured30s nominal lap, C8
leaves1.212945332 J with.769071646 J spill; C3 would spill5.769071646 J.
The fully no-spill capacity is8.769071646 J; nominal maximum drawdown is
6.787054668 J. Known old-trajectory raw reserve comparisons end before45.700;
new recovery/termination admission must be verified from the new actual run.
The sizing calculation is not future closed-loop admission.

The full run uses exactlyr=.100 m, period30 s, original centre and20.943951
mm/s reference speed, one full nominal lap before phase-equivalent weak,
medium and strong onsets; original pulse gains/ramp/hold/release remain in
physical seconds. Existing C2 pose capture and gentle contact reacquisition
are reused. Ordered80/120/160/240/320 ms quintic Brake candidates are admitted
only after complete original-plant prefix+paired successor verification.
SamefixedpiY serves ordinary and permanent terminal Yield. E guard retains
priority; a fallback is never called a direct guard.

Reproduction from the research worktree:

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
caffeinate -i $PY -m kuka_table_sim.stage8_200mm_study --available-capacity-J 8 --maximum-s 180 --out results/NEW_capacity8
$PY -m pytest -q
```

The controlled warmup precedes mission admission. admission_energy.json records
the actual initial banks and capacity separately. Worker-specific caffeinate
ends with its subprocess; no persistent power setting is changed. Evidence
remains finite deterministic offline simulation, without hardware/realtime or
uniform contact/intersample/robust guarantees. Actual results follow.

## Attempt 1 and fixed-profile refinement

`capacity8_attempt1` completes an uninterrupted67.691 s actual trajectory.
Weak:600 ticks inTrack, zero correction. Medium:370 corrected ticks inTrack,
peak.348061 Nm. Strong:103 corrected ticks, then verified fallback at61.310;
no H raw guard occurred. All declared quintic durations rejected a hypothetical
successor for tool speed, so the stored valid continuation was used. Strict
ordinaryYield61.391, actual paidRecover/rejoin67.761, fresh E raw guard88.290
fromTrack, permanentTerminalYield88.371, end90.871. Both floors/power/geometry
pass; full desired sequence fails only the strong-Hguard/no-fallback condition.
All actual native accounts independently reconstruct within1.92e−13 J.

Exact causal replay reproduces152,520 past native states bit-for-bit and all
five rejected future tails. The original inverse-dynamics stop loses contact,
then a slew-limited feedforward change causes tool speed to exceed.2 m/s.
Shorter quintics avoid that peak but miss the unchanged.03 rad/s handoff check;
they were rejected and never dispatched. Neither extra cap nor margin changes
can repair this physical continuation failure.

A targeted fixed alternative uses the EXACT existing piY request duringBrake,
with no new gains, ideal state or force cancellation. It retains actual held
commands, amplitude/slew, all native physical/account prefixes, the.03 joint
handoff, explicit entrypH<=1e−7 W and the complete same-piY suffix. Brake is
not relabelledYield until those checks pass. The first feasible declared
horizon for the rejected queue is320 ms: maximumtool speed.1292176 m/s,
force11.5953 N, stoppedjoint speed.0284366 rad/s, both floors positive,
positiveYieldpower1.506e−10 W. Both paired reserves come from this SAME actual
trajectory and all prefixes; reserve rise is physical, not an added margin.
The1 mm/s quintic desired endpoint velocity was a reference, never an actual
hard point-speed constraint. The same hard physical limits remain effective.

The optional `BrakeConfig.strategy='yield_damping'` is bound into the complete
route configuration hash. Default `joint_quintic` remains selectable and its
commands/native traces are bit-identical to checkpoint487f11b in a component
regression. Production-path exact-boundary tests5/5 pass;39legacy/component
checks pass. `capacity8_yield_brake_attempt2` starts a FRESH controlled setup;
it does not splice the successful diagnostic anchor into its trajectory.

```sh
caffeinate -i $PY -m kuka_table_sim.stage8_200mm_study --available-capacity-J 8 --maximum-s 180 --brake-strategy yield_damping --out results/NEW_capacity8_damped
```

Attempt2 completed and independently passes all requested one-lap event and
physical gates. Its genuine H guard61.322, paid Track handoff68.463, fresh E
guard88.751 and permanent TerminalYield88.872 are actual events. The first
attempt and all failed hypothetical tails remain retained.
