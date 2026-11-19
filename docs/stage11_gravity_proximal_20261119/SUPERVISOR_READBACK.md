# Stage11 independent supervisor readback

Saved completed run: `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/stage11_gravity_proximal_20261119/continuous_gravity_link4`.
Executable checkpoint `da70cb15d2445e77ee5ff0261592dc7e36172cef`; accepted Stage10 baseline
`310499699353c3b472eaa74711215950fd40965c`. All 135 files in the adjacent invocation's
frozen source tree match its recorded hashes. The inner config's inherited
`source_base_commit=302770c...` is historical scenario metadata, not the
Stage11 executable provenance. The readback JSON hashes the invocation and logs.

## What completed

One uninterrupted 92.992999999 s mission, absolute time
23.180–116.173 s; wall time 1957.923 s.
The final finite protocol is complete with no first failure and verified native
prefixes. The legacy all-demo check remains false: the strong H-guard target was
not reached. All 18 readback checks of the *observed* E guard, permanent
latch, ledger and input admission passed.

## Actual E guard

At 113.552 s, the preceding mode is Track and the actual dispatch is Brake,
with no QP on that tick. The raw E threshold is 15.007949561 mJ;
actual bE is 15.005631867 mJ. The prior 1 ms tick has
margin +1.296565404 µJ; the event tick has margin -2.317694023 µJ. H is 8 mJ,
above its 1.15 mJ raw threshold, so `both_near=false`.

The latest received paired packet is order 9036, sampled/sent
113.540 s, available/received 113.542 s; age at the
guard is 12.000 ms. R_E is
7.949560544 µJ and eta_E is 15 mJ. Both raw thresholds
match the logged paired reserves plus their respective fixed margins at every
tick (maximum error 0 J). Same-time ordering is settled balance →
E latch → QP suspension → verified suffix dispatch (`controller`). No candidate
failure occurs after the actual Track rejoin or at the E event.

Strict TerminalYield begins at 113.673 s, exactly the same
`fixed-compliant-yield-v1` used for ordinary Yield. All subsequent ticks keep
the terminal latch, no QP, no Track/Recover restart and no payment. The saved
strict terminal observation is 2.500 s, quiet;
it is not a new active terminal backdrive trial.

## Strong round and money qualification

The actual strong fallback is 61.760 s, triggered by a solved but
original-plant-rejected future candidate at 61.768 s.
The limiting row is `force_endpoint_lower_N:3`: raw residual 8.95502611e-05 N
against tolerance 1e-07 N. That rejected candidate is not applied.
The valid stored Brake is dispatched; ordinary fixed Yield starts 62.081 s,
Recover starts 62.861 s, actual captured Track resumes
66.461 s. There is **no human raw guard** in this run.

All three inputs start with actual H=8 mJ after independent clearance/full-bank
checks. Actual windows: weak 53.181–53.781 s; medium 57.181–57.981 s; strong
61.181–62.481 s. Track pays weak 0.207372028 mJ (7 jumps, 54.081–54.141 s)
and medium 1.359190637 mJ (46 jumps, 58.281–58.731 s), restoring H to 8 mJ.
After the strong window ends at 62.481 s, the first actual full-H,
contact-free/dwelled, captured Track state is 66.461 s, with available
E/H=1.611311109 J/8 mJ. Applied Track then continues for 47.091 s until
the genuine E guard. These timings and all round payment sums agree with
`final_native_metrics.json` and the separate passing native/protocol audits.

Total paid is 1.566562665 mJ, all in Track,
after the 0.300 s dwell, at the configured 3 mJ/s bound. There are no payments
in Yield or Recover; the selected recovery's initial H gap is zero. Thus this
is a paid Track-refill plus already-full verified Recover sequence. The legacy
`actual_paid_recovery=true` aggregate must not be read as paid ordinary Recover.

## Accounts and finite scope

Both actual native floors stay nonnegative. Minimum available E/H are
15.000725837/3.567843280 mJ; final E/H are
16.529487907/8.000000000 mJ.
E spill is 0 J; H spill is
12.496252888 mJ. Independent chronological settlement
of actual actuator work, signed native deltaUg, real payments and cap spill
matches logged native banks to 1.33e-13 J. The maximum reported full
chronological closure is 9.46e-14 J. Certified dissipation
credits remain zero. Both Yield modes have zero sampled positive pH and zero
positive outgoing work over their recorded intervals.

No dynamics were run for this readback. Common reserves and all physical prefix
claims remain finite native-node, exact-known-input evidence, not a uniform
intersample, uncertainty, recursive-feasibility, realtime or hardware guarantee.
Exact values, packet data, event ordering, round/funding details and hashes:
`/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/stage11_gravity_proximal_20261119/continuous_gravity_link4/supervisor_readback.json`.
