# Stage13 — physical site × planar direction sweep / 位置与方向比较

**Ten new short native trials completed; three genuine H guards, all at the
distal link5 site.** The six link3/link4 main-grid cases first encounter the
unchanged SEARCH/contact-quality reference domain. A separate circle-phase
control reaches a native upper-force candidate rejection. No threshold,
bank floor,15N ceiling, controller law or prior artifact was changed.

已完成3个真实材料点×3个方向，加1个圆周相位对照；每格只实跑一次。
视频是各独立试验 active 段的合集，**不是一条连续任务轨迹**。

## Matched setup / 匹配设置

All nine main cases start from the same actual Stage12 reconstruction at
60.879s: robot q/v, controller memory, previous applied torque, saved arrays
and banks are byte-identical. Available E=1.729418319J,H=8mJ; caps8J/8mJ.
Each new actual body/local port gets its own observer/J_H and fresh joint
continuation, queue and.300s quiet-dwell admission. Actual input onset61.181s.
No source trace is relabeled as a new execution; no in-run account reset.

Common declared input: K=120PiN/m,D=15PiNs/m,10mm anchor offset,
.25/.8/.25s ramp/hold/release, Pi=I−n*nT from the actual fixed table. Actual
**max|F_H dot n|=0N in every native trial**. Constant10N/200mm/30s circle,
gravity-settled E and Track lower boundNone remain as accepted in Stage12.
SEARCH,15N upper, torque/slew, geometry, two zero floors and backups remain.

| Site | Actual body-local material point [m] | Initial world point [m] |
|---|---|---|
|S3 proximal/link3|(.027575667,.007622000,.139257997)|(.206865,.002123,.636026)|
|S4 middle/link4, exact Stage12 point|(.003566333,.036660332,.112158333)|(.223283,−.115403,.705027)|
|S5 distal/link5|(.037649000,.089051664,.199730333)|(.493096,−.186600,.495649)|

Each is an exposed compiled visual-mesh triangle with a successful outward
visibility ray; body/local FK, actual generalized force J_H^T F, independent
power qfrc_applied·qdot=F·v_H and distinct Jacobians are verified. Pairwise
world separations are137.27/370.47/348.87mm. This is real force application at
different rigid-body points, not changed animation labels. Native sphere-union
geometry is a separate approximation: S3/S4 are8.864/6.583mm inside it; the S5
visual surface is2.932mm outside. No native human-body collision is claimed.

Directions are COMMON frozen world-coordinate anchor-offset directions, with
no per-site flip. Let t=(.9938455,−.1107751,0), r=(−.1107751,−.9938455,0):
D1=−t (opposing task tangent), D2=unit(−t−r) (oblique), D3=−r (lateral/radial).
These are known **bilateral virtual Kelvin–Voigt hands**. Actual forces rotate
with robot point/velocity and are not equal across cells despite equal gains.
All main force samples are inward except S4_D1:37.14% of nonzero-time samples
are slightly outward, max outward normal projection only.00618N. All three
genuine H-guard cases are100% inward in the measured nonzero samples.

## Compact measured table / 实测结果

Contact fraction means task Fn>0.001N over the actual human-active/nonzero
scientific interval; it includes Brake/Yield while human force remains on.
QP duration requires actual post-limit correction>0.01Nm, positive true TCP
tangent progress>20% nominal and positive task contact, all concurrently.
Peak force is measured, not k*offset. H minima are native minima, not a guard
margin calculated from unrelated extrema.

|Case|Peak F [N]|Min H [mJ]|Active contact [%]|QP+progress+contact [ms]|First actual dispatch reason|
|---|---:|---:|---:|---:|---|
|S3_D1|1.4304|7.0295|18.51|109|SEARCH reference domain|
|S3_D2|1.5946|4.7268|37.85|342|SEARCH reference domain|
|S3_D3|1.5212|2.8028|86.78|513|SEARCH reference domain|
|S4_D1|1.3835|7.3742|14.39|77|SEARCH reference domain|
|S4_D2|1.4889|6.3221|23.56|188|SEARCH reference domain|
|S4_D3|1.3829|4.2583|55.35|342|SEARCH reference domain|
|S5_D1|2.1584|1.1315|98.81|255|**H raw guard61.485s**|
|S5_D2|2.0508|1.1182|99.52|280|**H raw guard61.517s**|
|S5_D3|1.8094|1.1393|99.81|373|**H raw guard61.657s**|
|S4_D2_P50|1.3185|3.1866|98.23|335|solved candidate upper15N rejection|

All10 have valid finite executed prefixes, no solver numerical failure or
empty hard QP as their first stop, no floor violation, actual Fn<15N, and
maximum observed ledger closure≤2.05e−14J. SEARCH is the nominal reference's
contact-quality domain failure, sometimes in an uncommitted future proposal;
it is not an optimizer rejection or proof of actual zero contact at that time.
Cases end at the declared short observation, often in Brake/Yield; full
recovery/terminal behavior is not claimed from these cropped observations.

## Genuine crossings / 真实 H crossing

All three go directly Track→Brake, prior tick margin positive, no QP on the
guard tick. Raw switch is the logged common backup maximum-prefix R_H plus
the unchanged eta_H=1.150000mJ, **not the shaped QP threshold**:

|Case|Actual time [s]|BH [mJ]|RAW [mJ]|R_H [mJ]|Previous/event margin [microJ]|
|---|---:|---:|---:|---:|---:|
|S5_D1|61.485|2.114616|2.126403|.976403|+28.229/−11.787|
|S5_D2|61.517|2.274067|2.298148|1.148148|+9.253/−24.082|
|S5_D3|61.657|2.144606|2.145488|.995488|+22.974/−.882|

For S5_D1, Track Fn remains9.8273–9.9918N and true TCP tangent speed stays
20.964–22.698mm/s over the qualifying QP interval. Actual positive outgoing
work reaches6.868523mJ, with H minimum1.131477mJ and both physical floors
positive. Later human input can recharge H to its cap while the force remains
active; this is signed F·v work plus explicit overflow, not a reset or E-paid
refund. All three guards occur on real inward force at the verified S5 point.

## Observations / 对比结论

1. **Position materially changes which protection acts first.** Under these
   matched command settings, S5 keeps table contact and spends the human bank
   until a genuine H guard; S3/S4 unload contact and reach the reference domain
   earlier. 远端三格真实触发 H，近端/中段六格先走接触质量 fallback。
2. **Direction matters within the same point.** At S3/S4, D3 gives the longest
   concurrent QP/progress/contact and lowest H among the three directions.
   At S5 all three cross, at different times. This is a tested grid, not a
   monotonic law about all robot sites or all force directions.
3. **Force peak alone is insufficient.** Actual force histories differ because
   the same spring/damper acts on different point velocities/Jacobians. The
   distal peaks are also larger; there is no equal-realized-force site-only
   ablation or proof that distance alone caused the outcome.
4. **Circle position changes the tradeoff.** S4_D2_P50 uses the SAME fixed point,
   WORLD direction, gains and window at actual source50.000s/onset50.302s.
   Its actual E2.089602819J differs naturally from main E1.729418319J; H is8mJ
   and E shaping is nonbinding in both. H minimum becomes3.1866 rather than
   6.3221mJ, with a smaller force peak but more sustained contact. Actual
   dispatch51.140s rejects future51.142s native force15.015020N at the original
   upper gate. The unsafe candidate is not applied; actual maxFn14.831814N.
   同一世界方向在不同圆周相位的力/速度投影和接触结果不同，不能只看力峰值。

## One active-only compilation / 仅 active 段的单个合集

The sole delivered MP4 is `stage13_active_interactions.mp4` in the Stage13
result root. It is a hard-cut compilation of10 independent cases, not one
uninterrupted mission. No title cards/fades/prepush/inactive/post-release
frames. A video frame must map to a complete actually executed native sample
inside the known human window with |F_H|>**0.001N**. The scientific audit also
retains a1e−6N definition separately; neither uses pH=0 as disengagement.

Every clip shows actual site/direction/case, sim timestamp/mode, true attached
point/force, E[J]/H[mJ] plots with moving cursor, orange RAW thresholds and
separate shaped curves, using common scales. Nominal playback.25× at20fps
uses uniform native stride50; guard values are dated annotations on the first
subsequent frame, without inserting nonuniform event frames. Per-frame native
indices and active predicates are independently checked, including all seams.
Shot index, full decode, readable keyframe QA and exact hashes are linked in
ARTIFACTS.json/VISUAL_QA.md. No other final MP4 is delivered.

Tests:47 new/related regressions passed in8.09s; final video-only QA checks are
separately recorded. Main9 source arrays are byte-identical; geometry/model/
J_H/actual-force identities and every native ledger are independently audited.
The fixed model gravity and scripted force are known simulation inputs.
Finite native nodes, empirical margins and finite continuation horizons do
not establish continuous/robust/real-time/hardware or arbitrary-user safety.
No push, upload, external send, hardware or prior artifact changes.
