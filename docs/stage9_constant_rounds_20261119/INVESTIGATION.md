# Preserved first-run boundaries

The first continuous attempt is
`results/stage9_constant_rounds_20261119/continuous_constant10N_BH8`.
It is a64.520s applied, verified prefix, not full acceptance. The source,
255MB fast-tick JSON, native tape, rejected proposals and actual mode events
remain unchanged. Its inspected video is `visuals/attempt1_verified_prefix.mp4`.

All258,080 native samples, three actual8mJ onset gates and213 conserved paid
jumps passed independent physical/account checks. Weak/medium/strong full
restoration occurred at54.211/59.441/64.361s. Medium had218ms of>.01Nm actual
correction, peak.193716583Nm, with at least4.261435mJ inBH and2.771268mJ above
its raw guard during correction. This does not make the following failures pass.

## Strong successor membership

At61.550s the unissued10ms QP prefix was physically valid, but its proposed
fixed-law Brake suffix failed the unchanged.03rad/s stopped-entry condition.
The.32s candidate ended with max joint speed.030167344929rad/s; shorter
candidates also failed. The actual supervisor therefore used its still-valid
stored Brake→Yield continuation. This is a verifier rejection/fallback, not
an H guard and not an applied physical velocity-limit violation. StrictYield
began61.871s; verified paidRecover64.361s rejoinedTrack67.361s.

The causal probe reproduced153,480 actual native steps and151 paid jumps,
then the10 UNISSUED QP commands. Recordedq/v, realizedtorque and direct POST
ledger samples matched bitwise; nominal requestedtorque error waszero.
Without changing the piY law/gains, hard limits or margins, fully verified
.40/.48/.64s durations passed the original-model complete continuation gate.
For.40s the stop speed was.026264754rad/s; minbE3.771836J/BH3.972307mJ,
maxFn9.718223N, YieldpositivepH3.67e-10W<1e-7W, and ledgerclosure1.78e-15J.
The extended opt-in scenario uses these additional finite duration candidates.
The old duration profile remains selectable as `--brake-duration-profile legacy`.

## Late actuator/prediction coherence

At87.700s a private batch was rejected before changing the public physical
state: `causal controller/reference left exact certified torque route`.
The first two future QP rows were solved, each about.6Nm correction; after
packet6452 arrived at87.702s, the next eight rows were genuine cheapnominal.

The deeper cause was NOT a tiny correction being mislabeled in this actual
batch. The QP's raw torque was accepted within the unchanged1e-7Nm numerical
box tolerance. The private prefix evolved that raw torque, while route
certification processed it through the strict physical amplitude/slew path.
The first two raw→realized differences were1.30656e-8/1.61819e-8Nm. By the
next state this producedq/v differences1.127e-13rad/1.804e-10rad/s and a later
nominal-request difference1.761e-9Nm. The row at87.702s then differed from its
certified command by1.61819e-8Nm, correctly exceeding the existing1e-10Nm
nominal-identity check. No physical or ledger tolerance is increased.

The separate dispatch regression also demonstrates a real classification
corner: every solved QP correction, however small, must use candidate dispatch;
only an exact cheapzero witness uses nominal dispatch. The explicit5e-9Nm
regression rejects the wrong label atomically and executes the verified
candidate exactly. That correction alone did not resolve this actual batch.

The actuator-realization remedy must instead use the SAME processed torque
before private prediction, accounting, original-model verification and dispatch,
and retain the original affine/soft/lex/objective postchecks. Its exact late
replay and final full-run acceptance are reported separately in RESULTS.md.

## Strict contact-onset scope correction

The inherited cache also scheduled a second human window inside Yield. The
first reader checked only the three named primary gates, which was insufficient
for this user's requirement that EVERY later planned onset pass full-bank
Track admission. The first run's extra window62.681–63.431s is therefore an
additional scope failure, even though its physical/account checks passed.
The stricter reader inventories all actually admitted known-input windows,
including zero-force onset, requires a final completed summary, and requires
EXACT zero human force outside gated primary windows. Older reader artifacts
are retained, not silently overwritten.

`continuous_realized_extended` is a separately preserved legacy-input diagnostic.
It proved a genuine H guard61.729s, strictYield62.210s and paidRecover65.380s
with Track handoff68.380s. It was deliberately stopped after this evidence;
its ABORTED marker and checkpoint state that it is not a complete final run.

The final `continuous_three_rounds` configuration sets
`include_yield_followup=False`; the old input remains explicitly selectable by
`--yield-followup`. All physical limits, complete2.5s common fixedYield checks,
stop membership, guard margins and finite ledger checks remain effective.
The new terminal observation is quiet, not a new active-backdrive trial. The
same piY and preserved Stage8 active-compliance evidence remain on record.
New-run Yield motion is reported as actual displacement including coast,
without pretending an added-input or coast-subtracted comparison occurred.
