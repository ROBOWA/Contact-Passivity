# Stage13 independent readback / 独立核对

Ten actual native cases cover three material sites × three world directions,
plus one declared phase control. All ten native/planar/port audits pass. The
main nine saved robot, controller, previous applied torque and bank arrays
match byte-for-byte; the declared port/input configuration is the treatment.
All three initial world points and JH maps are distinct.

| Case | Actual peak FH [N] | Native min H [mJ] | Active task contact [%] | QP + progress + contact [ms] | First dispatch cause / time |
|---|---:|---:|---:|---:|---|
|S3_D1|1.430405|7.029519|18.51|109|SEARCH_nominal_contact_quality_domain @ 61.369s|
|S3_D2|1.594557|4.726839|37.85|342|SEARCH_nominal_contact_quality_domain @ 61.619s|
|S3_D3|1.521190|2.802780|86.78|513|SEARCH_nominal_contact_quality_domain @ 62.249s|
|S4_D1|1.383495|7.374235|14.39|77|SEARCH_nominal_contact_quality_domain @ 61.319s|
|S4_D2|1.488893|6.322099|23.56|188|SEARCH_nominal_contact_quality_domain @ 61.439s|
|S4_D3|1.382924|4.258267|55.35|342|SEARCH_nominal_contact_quality_domain @ 61.849s|
|S5_D1|2.158360|1.131477|98.81|255|H_guard @ 61.485s|
|S5_D2|2.050776|1.118237|99.52|280|H_guard @ 61.517s|
|S5_D3|1.809380|1.139304|99.81|373|H_guard @ 61.657s|
|S4_D2_P50|1.318540|3.186631|98.23|335|solved_candidate_native_or_successor_rejection @ 51.140s|

All three S5 directions genuinely hit raw H guards. All six S3/S4 main cases
first encounter the nominal SEARCH/contact-quality domain in the proposed
reference. Generic fallback labels are not optimizer evidence; those SEARCH
proposals have no optimizer call at their first failure.

S5_D1 at 61.485 s: actual BH 2.114615620 mJ ≤ raw 2.126402671 mJ,
where R_H = .976402671 mJ and eta_H = 1.150000 mJ. The previous margin is
+.028229389 mJ; the event margin is −.011787051 mJ. There is no QP on the hit
tick; Track directly dispatches Brake. Later incoming human work recharges H,
with no E payment or reset. The finite actual observation ends in Brake, so
observed Yield handoff/recovery is not claimed.

同一增益、斜坡和世界坐标方向并不产生相同实际力：材料点速度/Jacobian/机器人反馈不同。这里报告测量值，不把位置效应解释为独立于实际加载的因果定理。

The S4_D2_P50 control keeps the body/local point and global D2 direction but
changes the actual circle phase/state and actual source E (2.0896 J versus
1.7294 J); H remains 8 mJ. Only human_HOCBF soft rows are active in accepted
Track QPs for both S4_D2 runs; E rows are not binding. P50 has minimum H
3.1866 versus 6.3221 mJ and active task contact 98.23 versus 23.56%. It first
hits a future candidate's native 15 N upper gate rather than SEARCH. No H guard
occurs in P50.

All actual FH · table normal = 0. Native Fn maximum is 14.831814 N < 15 N;
worst independent closure is 2.05e−14 J, and both physical zero floors remain
valid. S4_D1 is a bilateral near-tangent case: 37.14% of nonzero native time
has outward projection, maximum +.006177 N. All other main cases are inward.
This is a known virtual hand, not a friction-constrained native human collision
model.

Scientific active samples require a scheduled window, complete .25 ms substep
and |F| > 1e−6 N. The video-only crop uses |F| > .001 N without changing
forces, controls or raw thresholds. Physical task contact is separately
defined by Fn > .001 N. Closest Track margins use BH/raw from the same actual
settled fast tick. Guard events are separate because their logged mode is
already Brake.

No 93 s replay, controller tuning, hardware, external communication or upload.
This is finite deterministic known-input/source evidence only.
