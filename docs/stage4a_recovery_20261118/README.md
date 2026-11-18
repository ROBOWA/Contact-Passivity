# Stage 4A: independent paid-refill and Recover fixtures

**Locally validated Stage 4A: 334 full tests, 112 focused component tests,
and 29 independent saved-evidence checks pass.** The final artifact directory
is `results/stage4a-independent-validated-20261118/`. This increment implements
independent Section 6 replenishment and Section 7 Recover fixtures; the complete
integrated multi-push study is deferred. Accepted source baseline is
`7dc7608684ec85c834ce2ff8950f2bbee4d08c6d`, branch
`research/kuka-dual-ledger-stage1-20261118`.
It uses the user-supplied formulation details; the dissertation PDF is not
locally available and no unsourced PDF wording is asserted.

## Source state and physical scope

`recovery_study.py` starts from the accepted Stage 3 circular KUKA pipeline and
physically executes the strong hand case: admitted QP intervention, genuine
human guard, actual Brake and the shared compliant Yield. The next snapshot
is taken at approximately **14.1 s**, after hand release and **0.3 s** of
observed clearance. Its strict Yield entry is approximately 12.083 s; actual
available controller balance is 19.008656672 J and BH is 0.002223073571 J.
These are settled physical balances, not freshly assigned demonstration tanks.
The source seed and original histories remain preserved.

Each independent branch forks that state, applied previous torque and
controller/reference state. The low-funding component alone declares a new
initial **Ec=1.01 J**, Emin=1 J and the same source BH. It is explicitly an
initial-budget counterpart, not a depletion event along the main trajectory.
No account, pose, velocity or time is reset after any case's first step.

Powers retain the established signs: `Pa=tau_a^T v` uses actual applied torque
including compensation, and outgoing `pH=-fH^T JH v`. Ec and BH remain separate:
zero unverified dissipation credit gives `Ecdot=-Pa-oE` and
`BHdot=-pH-oH`. A transient Ec increase from negative actual motor work is not
a model-residual refund or a tank reset. Gravity, elastic contact energy and
predicted contact error are not dissipation credits.

## Paid transfer and independent contact

A paid event is exactly `(Ec,BH) -> (Ec-Delta,BH+Delta)`. The runner targets
BH=0.05 J with rate **0.04 J/s**, attempting at most **0.0004 J per 10 ms**
slow tick; missed ticks do not create catch-up credit. Transfer requires
ordinary Yield, no terminal latch and contiguous independent no-contact dwell.
Contact is the known coupling/activity branch, including zero-force ramp
endpoints. Zero force, zero pH or a quiet robot alone do not prove clearance.
Native samples are 0.25 ms; the configured maximum observation gap is 0.3 ms.
The required dwell is 0.3 s. Any active contact freezes transfer immediately.

With full remaining target gap `g`, cached prefix debit bounds `DE,DH` and
paired terminal reserves `REndE,REndH`, necessary whole-funding checks are
`bE >= g+DE+REndE+etaE` and `BH+g >= DH+REndH+etaH`. Paid-funding margins are
1 mJ / 10 µJ; raw supervisor margins are separately 1 mJ / 50 µJ. Margins are
empirical simulation coefficients, not physical floors or uniform error proofs.
The two terminal reserves refer to the same physically replayed trajectory.

Arithmetic alone never admits payment. Before actual mutation, the proposed
post-transfer state and an additional conservative **entire remaining gap paid
upfront** state are resettled through every cached Pa/pH sample using the exact
`DualLedger` arithmetic, including any changed upper spill. All account prefixes
and the joint termination continuation must remain valid. This account-only
reuse is restricted to the declared ledger-independent reference/torque/hand
policy. The runner also verifies future nominal-QP row margins, bounding
thresholds by **maximum future drawdown**, current raw/shaped thresholds and
inflight reserve messages. An initial reserve alone would not bound future
reserves after recharge. `funding_audits.json` retains the gap, funding budget,
post-paid minima, threshold bounds, row margins, model hash and route revision.

The actual paid jump is installed first. The fast guard then sees the actual
post-jump balances at that same simulated time; only afterward may Recover be
admitted. A pre-paid guard signature cannot authorize the changed state.
Insufficient whole funding permanently latches terminal destination. This
fixture is already in audited fixed Yield, so direct terminal continuation is
allowed only after confirming that the complete suffix uses that same law,
with actual slew/account/physical and strict outgoing-power checks. It is not
a false claim that an arbitrary controller is safe because it has stopped.

## Conditional exact route, physical recovery and recontact

The affordable route is a planned nominal torque prefix plus **one** verified
common Brake→Yield continuation, not a 1 s future rollout rebuilt every tick.
Every covered successor has the remaining exact prefix and joint termination
suffix. Native resolved physical/account limits and actual amplitude/slew
processing are checked. Signed reserves are rebased to each current boundary,
including recharge and upper spill; floors are never clamped.

Virtual rates are 1 kHz fast / 100 Hz slow, with alternating 3/2 ms simulated
reserve delivery latency. Common termination includes the initial 1 ms held
torque, 80 ms actual-dynamics Brake and a **1 s attached fixed-Yield horizon**.
This is shorter than Stage 3's 2.5 s envelope and is explicitly finite. Both
ordinary and terminal Yield use `piY=qfrc_bias-(20/s)M(q)v`, without a posture
spring or a latch-dependent gain. No indefinite or arbitrary-human guarantee
is claimed.

Reuse requires the exact native state/time, balances, previous actual torque,
model/configuration, complete known-hand trace and reference/pending revision.
Same-boundary coverage tokens avoid duplicate model serialization; they cannot
authorize another boundary or a changed post-transfer certificate. Proof
buffers/mappings are read-only. **Every actual dispatch still independently
checks the plant model SHA and hand identity** before actuation, then compares
actual resolved balances and the physical successor with the certificate.
The independent QP contact predictor retains solref 0.021 versus plant/native
verifier 0.020. Applied steps in this conditional no-human route must remain
the nominal zero-slack QP optimum; no active-correction recovery result is
claimed. Native contact derivative discrepancies remain a limitation of the
local analytic HOCBF model, not a continuous native-contact proof.

Recover uses measured current TCP position, velocity and dynamically consistent
acceleration. If table contact is absent, it first performs a physical normal
approach with a smooth tangential stop. Actual touchdown initializes a **1.2 s
C2 Cartesian connector** from measured position/velocity/acceleration and a
**1.2 s smooth force-reference ramp** starting at measured normal force. It
joins the circular reference at nominal phase speed without a pose jump.
An initially contact-free NormalApproach does not become Connector until
actual contact acquisition; the force target stays zero until then, and an
unsuccessful approach times out instead of falsely declaring recovery.
Recover permits 0–15 N; its approach interval is
not successful tracking of the eventual approximately 10 N task force. Track
requires at least 5 N in the recorded acceptance checks.

Track handoff requires **100 ms of consecutive actual capture**: tangential
position error <=5 mm, full TCP velocity error <=3 mm/s, acceleration error
<=0.01 m/s² and normal-force error <=0.25 N, after reference status reaches
Track. The next same-time guard admits handoff from measured evidence, not
predicted connector completion alone.

Reference C2 continuity does not imply C2 measured motion or uninterrupted
contact. The final rejoin has **130.5 ms of Fn=0 during Recover**, including
**113 ms during the connector**. Peak transient capture errors are 7.413 mm,
50.360 mm/s and 1.498 m/s²; Track is deliberately withheld during these
transients. The sustained 100 ms just before handoff has maxima **2.332 mm,
1.418 mm/s, 0.0099665 m/s² and 0.013735 N**, all within the declared limits.
The connector's initial x/v/a match the dynamically consistent actual jet
exactly in saved samples; its analytic circular endpoint jet matches to
floating-point precision. Phase/rate/acceleration continue unchanged across
the later supervisor handoff.

The two recontact fixtures change the known input revision during refill or
connector motion. Old no-contact route coverage is invalidated before dispatch.
A fresh current-state native common Brake is verified against the new scripted
hand, transfer stops, phase freezes in actual Brake/Yield, and only the fresh
suffix is applied. This tests declared input revisions; unmodeled arbitrary
recontact is outside the exact-route certificate.

Each recontact fixture stops after that one finite Brake/Yield response. The
reusable dwell/refill and Recover APIs permit another separately verified
cycle, but repeated automatic recovery cycles and the integrated multi-push
clip are not exercised in this increment.

## Validated outcomes and reproduction

Final directory: `results/stage4a-independent-validated-20261118/`.
Earlier pilot directories remain preserved.

| Case | Paid energy / events | Recorded outcome |
|---|---:|---|
| Rejoin | 0.047776926429 J / 120 | BH=0.05 J; measured Track handoff at 16.999 s |
| Insufficient funding | 0 J / 0 | Permanent TerminalYield; no recovery or transfer |
| Recontact during refill | 0.004 J / 10 | Fresh Brake→Yield; no subsequent transfer |
| Recontact in connector | 0.047776926429 J / 120 | Recover interrupted; fresh Brake→Yield |

All four final cases have positive account minima and strict Yield maximum
positive pH / positive human work of **0 W / 0 J**. Maximum paid-jump
conservation error is 3.56e−15 J; maximum ledger closure is 2.46e−13 J.
Completion also gates
physical limits, force envelope, transfer rate/contact prohibition, ledger
closure, strict Yield power and each case's required outcome.

| Case | Minimum bE / BH (J) | Signed human work (J) | Applied QP-corrected steps |
|---|---:|---:|---:|
| Rejoin | 18.7002382 / 0.00222307357 | 0 | 0/1909 |
| Insufficient | 0.01 / 0.00222307357 | 0 | 0/0 |
| Recontact in fill | 18.9326222 / 0.00222307357 | −0.000182506692 | 0/0 |
| Recontact in connector | 18.6447351 / 0.00222307357 | −0.000183687036 | 0/420 |

The two fresh recontact common rollouts predict and realize the same paired
prefix reserves: fill **(0.07203472155 J,0 J)**; connector
**(0.06151198103 J,7.12085473e−7 J)**. The connector's positive Brake human
work is 0.7121 µJ and is paid by BH; it is not hidden in the zero-positive-work
Yield result. Human force peaks and exact link-point/anchor configurations
are in `evidence.json`. New hand profiles use link5 local(0,.04,.12), K40/D5,
an upward 5→7 mm anchor move and a 0.75 s smooth contact window. This is a
tested known profile, not every force within a magnitude envelope.

For rejoin, physical motor work is **−0.710149769 J**. Ec therefore rises
despite paying 0.0477769264 J; the balance is exactly actual motor work less
the paid transfer, with zero dissipation credit. It is not a reimbursement of
gravity/elastic/model energy. The earlier Stage3 low terminal-budget pilot
failure and Stage4 unevaluated-qacc probe remain recorded; neither is rewritten.

The fixed reference/physical prefix has 3099 fast steps: 1190 waiting, then
normal approach, connector, circular capture and 200 ms applied Track.
Recover starts at 15.290 s and measured Track begins at 16.999 s. Planning took
49.904 s wall, of which the one original-model route certification took 2.468 s.
Rejoin execution took 106.691 s: 14.902 s cached ledger rebase, 1.939 s nominal-QP
checks, 43.699 s dispatch, with remaining manager/model checks and logging.
Other case wall times are 29.391 /35.429 /93.828 s. These host measurements ran
alongside regression checks; virtual 1 kHz/100 Hz is not a realtime claim.

From the continuing KUKA worktree, use a new output directory:

```sh
PY=/Users/carl/code/contactPassivity/.venv/bin/python
$PY -m kuka_table_sim.recovery_study --out results/NEW
# Reuse an existing audited physical seed instead of repeating its history:
$PY -m kuka_table_sim.recovery_study --out results/NEW_FROM_SEED \
  --seed results/stage4a-recovery-probe2-20261118/seed
$PY -m kuka_table_sim.recovery_evidence --results results/NEW --out results/NEW/review.json
$PY -m kuka_table_sim.recovery_plots --results results/NEW --out results/NEW/cases.png --jets-out results/NEW/jets.png
$PY -m pytest -q
$PY -m pytest -q tests/test_paid_recovery.py tests/test_recover_reference.py tests/test_recovery_certificate.py tests/test_recovery_supervisor.py
```

`--case rejoin|insufficient|recontact_fill|recontact_connector` selects one
independent fixture. The CLI refuses an existing output directory. Artifacts
include the seed/configuration, planned physical route, actual native logs,
timestamped ticks/events, transfer jumps, funding audits and case summaries.
Source modules are `paid_recovery.py`, `recover_reference.py`,
`recovery_supervisor.py`, `recovery_certificate.py` and `recovery_study.py`.
`full_validation.txt`: 334 passed in 306.40 s; `component_validation.txt`: 112
passed in 10.45 s. The full suite includes two fresh physical integration tests,
all 220 accepted prior tests, and the new component checks. `evidence.json`
contains 29 saved-data checks and exact raw-file sizes/SHA256. `source_manifest.json`
records source/version and seed hashes. `cases.png` and `jets.png` are raw,
unfiltered saved-data plots. No full multi-push clip, hardware run or push was made.
