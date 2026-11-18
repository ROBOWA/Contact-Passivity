# Stage 8 continuation — exactly 200 mm commanded diameter

User correction: radius **0.100 m**, diameter **0.200 m**, initially period **30 s**
at the original 20.943951 mm/s reference speed. Prior 25/22.5 mm radii are
historical diagnostics only. The validated C2 recovery/paid rejoin and exact
controlled-entry adapter are retained. Original controller budget remains 3 J
available, human budget 4.2 mJ; no budget inflation or in-run resets.

The 22.5 mm background worker was stopped with a signal scoped to its exact
command after the correction. Its last saved checkpoint and files are retained;
no full-run completion or 200 mm result is claimed. The 25 mm actual finite
trajectory completed through paid Recover and fresh E-first terminal latch,
with the recorded earlier fallback instead of desired strong H guard.

Next gates: original-centre full-size geometry/actuator/force/whole-tool audit,
controller work affordability, feasible centre if needed with radius fixed,
then one uninterrupted full-size run. The optional bounded Brake duration
family will be independently verified without relaxing stopped-entry, slew,
force, physical floors or joint successor checks. This is finite deterministic
offline simulation, not a continuous/robust/real-time or hardware guarantee.
