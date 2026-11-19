# Stage 10 model/sensing axes / 独立短程测试

Source baseline `3d38cc1a5dd6f0dda37670fae7e5d0dd59822d67`;
new code is opt-in. The accepted Stage9 mission is unchanged.
See `theory_crosswalk.md` for the actual local PDF and estimator/guarantee gaps.

## Method / 方法

Each speed/plant setting reaches its source state from HOME through the original
controlled approach and continuous 200mm circle entry. Radius=.100m, force
reference=10N, original centre, no physical-state teleport. Sources are matched
at phase approximately 2.92587rad (nearest 1ms tick; 1.5× has a .000105rad
quantization difference). Their complete integration/controller/actuator state
and exact compiled plant are saved. Independent mission balances are admitted
only at fixture start: bE=3J/cap8J, BH=8mJ/cap8mJ. No reset, refill or extra
human input is added during these short cases. A passing source is not a new
full-turn or uniform operating-envelope proof.

The4 speed+5 friction+5 stiffness records include the same nominal baseline
three times (14 replay records,12 distinct parameter conditions). The8 causal
noise seed cells include two identical zero-noise tapes. These deterministic
repetitions check reproducibility and are not independent statistical samples.

For speed/friction/stiffness cases the known **direct** human force is world
+Y at `link5` local point `(0,.04,.12)m`: .2N quintic ramp/plateau/release,
20ms delayed onset, 50/100/50ms segments, .030Ns impulse. This is separate from
the spring–damper enhanced-demo hand. Its shaping derivative is
`dpH=-fdot dot vH-f dot aH`, not a reused spring/damper formula. Actual native
work and generalized-force point power are independently checked.

The predictor uses nominal friction and positive solref `(.021,1)`; native
plant verification uses the actual compiled model. Truth verification remains
a simulation oracle conditional on a known input program. Every admitted
candidate has both-account native prefix and common-successor checks. A solved
QP is not itself a passing operating point.

## Speed / 速度

Native Track force RMS below is computed over every resolved .25ms physical
sample while mode is Track, relative to constant 10N. Fast-tick endpoint RMS
is retained separately in machine tables. Tangent speed uses the logged held
reference phase; it is actual tool velocity, not the command.

| Speed | Command mm/s | Actual Track mean mm/s | Track ms | Native Fn RMS N | Peak applied delta Nm | Assessment |
|---|---:|---:|---:|---:|---:|---|
| .5× |10.472|10.480|240|.004072|0|Complete Track; zero correction|
| 1× |20.944|21.104|240|.008504|.123642|Complete Track; 15ms above .01Nm|
| 1.5× |31.416|35.435|240|.106450|.385864|Complete Track; 81ms above .01Nm; larger path/force error|
| 2× |41.888|46.052|100|.671360|.600000|Solved proposal lacks verified successor; stored Brake/Yield used|

At 2× the actual fixture begins at 16.195s. At actual 16.295s a proposed
successor is rejected: its **hypothetical** Brake reaches .20140722m/s tool
speed at 16.3145s against the .2m/s hard cap. This failed proposal is never
applied. The still-valid stored continuation executes Brake for321ms then
fixed Yield at16.616s for2.5s. Actual floors remain positive
(bE≥2.716895J, BH≥7.049832mJ), force≤12.494452N, zero positive Yield power/work
(the declared force window has ended), ledger residual≤2.354e-14J. This is
protected fallback **and failure to complete the requested Track fixture**,
not hard-QP infeasibility, actual physical violation or a physical-impossibility
theorem. Reducing to the separately tested 1.5× source completes this finite
case, an empirical speed-planning mitigation. It is not a formal boundary.

## Plant-only contact mismatch / 真实接触参数变化

Friction factors .6/.8/1/1.2/1.4 are tested one at a time, prediction frozen.
All five finish240ms Track. Native Fn RMS .00850282–.00850683N,
peak correction .123614–.123696Nm, minimum BH≥7.539504mJ. The small response
means this modest pulse/source barely excites friction-cone calibration;
it is not evidence for broad unknown-friction robustness.

A second independent axis scales native virtual normal stiffness by
.6/.8/1/1.2/1.4 at equal impedance/residual, with fixed native damping
coefficient. This uses `dampratio=1/sqrt(kfactor)` at timeconst=.020s;
predictor remains(.021,1). It is not a global linear contact spring or a
certified task-storage model. All five complete240ms Track:

| k factor | Native Fn RMS N | Path RMS mm | Peak applied delta Nm | Peak prefix debit prediction error µJ |
|---:|---:|---:|---:|---:|
| .6 |.008667|.264881|.125872|4.50855|
| .8 |.008563|.158167|.124457|1.22285|
| 1 |.008504|.125952|.123642|.86656|
| 1.2 |.008467|.121447|.123110|2.30045|
| 1.4 |.008442|.124736|.122732|3.34103|

All have15 actual corrected ticks above .01Nm; BH≥7.539307mJ, zero floor
crossings, and maximum settlement residual9.77e-15J. These finite native
truth-gated cases do not establish admissibility under unobserved plant bias.

## Sensing / 测量噪声

The retained `noise_v1` eight-case batch is **known-noise-tape diagnostic only**:
future deterministic seed values were available inside multi-tick planning.
Its individual FT samples were time-aligned, and its zero-noise physical tape
matches the baseline, but it is excluded from causal robustness counts.
`SCOPE_CORRECTION.json` preserves this qualification without changing logs.

The initial strict causal15ms-ramp diagnostic (`noise_causal_v1`) is retained
as a failed input-profile case. Even at zero noise it reaches11 Track ticks;
at actual23.191s the QP ultimately solves (after numerical recovery) but its
independent native endpoint predicts15.247474N>15N, row
`force_endpoint_upper_N:3`. This is **solved-then-native-prefix rejection**,
not hard infeasibility, successor failure or an applied force violation.
The candidate is never applied; actual tape peak13.961454N and stored
Brake/Yield/floors remain valid. A subsequent50ms-ramp zero-noise causal pilot
passes60 Track ticks with force≤10.036236N. This is a measured finite
input-retiming mitigation; the faster profile is not attributed to noise.

The final replacement causal batch uses one actual fast tick per proposal,
fresh actual past FT before each new QP, with an interface assertion preventing
multi-tick bypass. The fixed backup uses no FT/noise. The matched direct pulse
uses onset5ms, original ramp50ms, hold100ms, release50ms. Its **60ms observed
prefix** covers the first ramp plus5ms of plateau, not the complete force
episode; the joint continuation is certified against the entire known
remaining input. Nominal scalar normal FT noise levels are
0/.1/.3/.6N with deterministic seeds17/29. Actual empirical RMS/sample counts,
force/tracking effects and solved-versus-applied outcomes are saved in its
machine tables. All8 final causal cases complete60ms Track (480 actual
one-tick decisions,1,920 native samples) with all48 saved causality checks true.

| Configured noise RMS N | Native Fn RMS N, seeds17/29 | Actual noise RMS N, seeds17/29 |
|---:|---:|---:|
|0|.013503/.013503|0/0|
|.1|.042071/.048717|.099992/.107159|
|.3|.117443/.136785|.299975/.321478|
|.6|.208924/.217392|.599949/.642957|

Actual force over all8 prefixes is9.556001–10.518698N;
BH≥7.911290mJ, actual peak QP correction .125831–.126001Nm.
There is no fallback or actual violation in this finite noise grid. The cases
use a healthy full human budget at one phase; they do not bracket a causal
noise-failure boundary, nor cover another phase, longer noisy missions or
extra delay. Total measured case wall time1,330.53s for .480s applied simulation
confirms this is offline verification, not realtime control.

Injection changes only the private controller FT sample so its corrected
normal becomes `Fn_est+epsilon`. Actual MuJoCo force, human input, actuator
work, banks and original-model verifier remain separate. The source FT age is
.250ms. This remains a finite causal sensor-channel experiment with ideal COM
acceleration and known scripted human input; no deployable human-force/contact-
point estimator, robust uncertainty work bound, added latency envelope or
uniform passivity theorem is implemented.
The plant parameters and scripted input are held fixed for sensing comparisons;
the physical trajectory/work can change through the noisy feedback controller.
Those changed native quantities are still settled truthfully, rather than
replacing ledger truth with the corrupted measurement.

## Human-force FOH sensitivity / 人端估计的同状态候选对比

This separate8-point study is **CANDIDATE ONLY; no resulting torque is applied**.
It pairs the actual FT-noise loops above with human-force prediction sensitivity
without pretending an installed robust estimator exists. The source is the
accepted zero-noise pilot at tick57: t=23.237s, phase2.938017rad. Its first228
native samples and full controller nominal output are reconstructed exactly
from the saved admitted command tape. Physical state and both banks remain
unchanged across all8 alternatives.

At the independently known active `link5` point, true force is +Y .2N and true
outgoing power is3.054694mW. Synthetic current/past scalar force samples1ms
apart receive noise0/.1/.3/.6N, seeds17/29. Their backward finite difference
defines a causal FOH force/rate prediction for one step; the QP receives no
future observation. Actual native force and original-model truth gate stay
separate. The current activity row remains active even if an estimated force
or power is zero. JH/contact point are known exactly; no point uncertainty is
tested.

All8 candidates pass native prefix and joint successor checks at this one
healthy-budget state. Seed17's nonzero-noise alternatives retain zero correction;
seed29 gives .2997895Nm candidate corrections with human shaping slack
1.170894/3.868257/7.902759 **W/s**, respectively. Controller slack is0W.
At .6N/seed29 the current estimated force is.666068N, estimated derivative
542.914N/s and estimated outgoing power10.173170mW. The maximum observed
two-account prefix debit prediction error is10.073004µJ over one1ms step;
the native counterfactual contact force remains below11.260491N. These are
truth replays **if the candidates were applied**, not actual extra robot motion
or an applied noisy human-port controller.

The unfiltered derivative amplifies sample noise; Gaussian RMS is not a hard
work/derivative bound. This experiment does not supply the missing FOH
f/g/contact-point uncertainty budget or a deployment verifier. A bounded causal
estimator and validated uncertainty/stop envelope remain proposed mitigations.
Measured gate acceptance at this state is not universal noise robustness.
Exact force, rate, power, signed work, slack and candidate-only status are in
`human_force_candidate_sensitivity/compact_results.{json,csv}` and the labeled
`candidate_sensitivity.png`.

## Reproduction and evidence / 复现

Worktree: `/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118`.
Python: `/Users/carl/code/contactPassivity/.venv/bin/python`.

```sh
python -m kuka_table_sim.stage10_model_axes --out results/REPRO_speed --axis speed --phases 0 --track-s .24
python -m kuka_table_sim.stage10_model_axes --out results/REPRO_friction --axis mismatch --phases 0 --track-s .24
python -m kuka_table_sim.stage10_model_axes --out results/REPRO_stiffness --axis mismatch --mismatch-parameter stiffness --phases 0 --track-s .24
python -m kuka_table_sim.stage10_model_axes --out results/REPRO_noise --axis noise --phases 0 --track-s .060 --ramp-s .050 --hold-s .100 --onset-delay-s .005 --noise-forecast-mode causal
python -m kuka_table_sim.stage10_human_estimate --out results/REPRO_human_estimate --pilot results/stage10_stress_20261119/model_axes/noise_causal_slow_pilot/noise_0N_seed17_p0 --tick-index 57
python -m pytest -q tests/test_stage10_sensing.py tests/test_stage10_stress_core.py tests/test_stage10_human_estimate.py
```

Optionally reuse exact hash-verified controlled sources using
`--source-cache-root results/stage10_stress_20261119/model_axes/speed_v2`.
Do not replace a running mission state with a saved source mid-run.

Machine evidence under `results/stage10_stress_20261119/model_axes/`:
`speed_v2`, `friction_v1`, `stiffness_v1`, and final causal noise batches contain
`results.json`, `compact_results.{json,csv,png}`, exact source records and
per-case native logs/ticks/events/attempts. Noise adds saved sample/injection
audits. Source manifests archive new code available when each worker started;
final source and tests are committed by the parent stage. Earlier source
snapshots remain historical. All wall times are offline measured compute,
not a claim of 1kHz real-time operation.

Canonical speed results are now `speed_repro_v1`: four new hash-frozen replays
from the verified controlled source snapshots. All53 native fields, events,
configuration and physical metrics match `speed_v2` exactly. The old worker's
missing source-freeze record remains historical; the replacement's complete
local package archive and `historical_parity.json` close this gap without
pretending a missing historical hash existed. The four replacements are not
four extra tested conditions. Final canonical causal noise is
`noise_causal_final`, combining the8 actual case records from the pilot,
`noise_causal_zero29` and `noise_causal_levels`, once each.
