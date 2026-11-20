# Stage13 A contact-policy implementation and validation / 修复验证

已实现两项 opt-in 修复；默认路径不变。仅 A worktree、无硬件或共享环境修改。以下主结果来自 `matched_final`，同一原始 anchor/input，历史 TCP 0.2 m/s policy、无正 Track force lower，observation maximum=2.25 s（runner 的完整 block 可略超过该值）。

## 实际匹配结果 / Actual matched execution

| Case | native Fn range N | endpoint max N | E min J | H min mJ | actual Search | final mode |
|---|---:|---:|---:|---:|---:|---|
| S3_D3 | 0.000000–9.987613843 | 9.988043378 | 1.664304661 | 2.245059454 | 1 | Track |
| S4_D1 | 0.000000–9.987613383 | 9.988043000 | 1.679378444 | 4.290565575 | 2 | Track |
| S4_D2_P50 | 0.000000–15.354682565 | 15.353881921 | 2.025603975 | 1.156461920 | 0 | Yield |

三例 native exact prefix 均 verified，candidate failure 列表为空；c_T=c_R=0 J，actual human-power identity 差为 0，ledger closure 最大为 1.78e-14 J。 unexpected contact=0；最大 joint speed=0.169572046 rad/s，slew 使用率最大 1.0000000000000002（浮点舍入；原 tolerance 未变）。

### P50：确实放行并执行了历史 rejected candidate

在 actual tick 51.14200000015318 s，QP=`solved`、native truth accepted=true、torque 与历史 rejected candidate **逐元素完全一致**。native start max=15.011205349812 N、endpoint=15.015019983382 N；raw target margin=−0.015019983382 N（旧 verifier margin 含 1e−7 N tolerance，为 −0.015019883382 N）。原拒绝不再在 native/route/actual dispatch 被重复否决。actual ledger 只记录执行工作，未记录被拒分支 credits。

实际 Fn>15 N 从 **51.14225000015318 到 51.47100000015475 s**，累计 **0.328750000002 s**，峰值 **15.354682565334 N**；51.47100000015475 s 返回 ≤15 N。高力实际覆盖 325 个 solved-QP fast intervals，另有 Brake 的 4 个 not_run intervals。它不是仅接受 preflight。

51.467000000154734 s 的真正 Brake 原因为 **human raw guard**；前一 tick H=1.342274673982 mJ、θH=1.342253853892 mJ，gap=+0.000020820090 mJ；同刻 H=1.338166933445 mJ、gap=−0.004086920446 mJ。E=2.025790536606 J，远高于 θE=0.015185323323 J。Yield 在 51.6280000001555 s 实际进入，观察到 52.25800000015851 s。

15 N 在此 opt-in native policy 下不是实际硬上限，也没有新增更高的绝对 cutoff；保留其 affine target。物理力达到 15.354683 N 是已观察的政策代价，不应被“solved/verified”字样掩盖。其他约束、两 bank、备用覆盖和 strict Yield power 仍须成立。

### Low Fn：真实 SEARCH / phase retention / reentry

入口保持 5 N deficit threshold / 10 samples；重获 >6 N / 20 samples，切向 rate 0.1 s C2 pause/restore。沿用 normal search/lag governor、4 s timeout、0.03 m budget/floor/HOLD；新逻辑不会把弱/无 task contact 本身当 supervisor fault。

| Case | actual SEARCH intervals s | subsequent actual phase advance rad | final rate rad/s | actual TCP xy displacement mm | observation end s |
|---|---|---:|---:|---:|---:|
| S3_D3 | 62.258–62.749 | 0.069324478 | 0.209439510 | 4.454102 | 63.131 |
| S4_D1 | 61.319–61.844; 61.914–62.409 | 0.140533911 | 0.209439510 | 12.870075 | 63.131 |

S4_D1 的第一次重获只有 0.004301611 rad 的实际 reference progress，rate 只恢复到 0.172461008 rad/s，70 ms 后再次 SEARCH；实际 TCP xy 位移约 0.089537 mm。第二次重获后恢复 full rate。S3_D3 原来 62.258 s 的 future SEARCH 现在成为实际执行的 SEARCH，62.749 s 重获后 full rate 恢复。两个低力 case 都有 Fn=0 N 的实际样本、rate=0 的保持段，未因零接触转 Brake。较大负 signed FT 输入由 focused test 覆盖，不宣称本批 unilateral physical contact 出现了真实拉力。

上述 TCP 位移由已执行 q 的 native-model FK 重算；reference phase/rate 来自实际已提交 controller。没有将预演当成进度。force target 仍在重获后 1 s ramp 内：本次观察终点尚不足以声称 10 N 稳态误差、长任务完成或反复扰动可靠性。

## 对照与额外检验

- 默认 S4_D1 新执行仍在 61.319 s 发生原 circle-domain failure / Brake；其 6960 个 native rows 与历史归档的 t/q/qdot/torque/P_a/p_H/E/H/task-force 最大差均为 **0**。旧行为没有被默认改变。
- P50 与 S3_D3 的 archived controls 使用各自已审计的相同 source/input；本次保留其 exact archive hashes，并为 opt-in 复制原始 anchor/site/model。最终数据的源码归档与当前 `kuka_table_sim/*.py` 全部一致。
- `native_stress_final` 独立原生 fixture：附近 normal target 15.05 N，affine target 仍 15 N；解析 nominal optimum（solved_nominal）、native max=15.048238098525 N、endpoint=15.048473312780 N，完整 backup feasible，实际执行 4 substeps，bit-exact parity，c_T=0。这不是历史 Stage13 10 N case，也不是新的正 credit 试验。
- 同状态的明确负例使用原 joint7 slew 上限：request step=0.2 Nm、允许=0.15 Nm，native Fn max=15.096999241706 N；仍因 torque_slew 拒绝，未执行/记账。另一个 tightened-speed 负例仅为测试 fixture，未改实验 gate。
- authentic S5_D2 的相邻 bank/threshold 对在单元测试中保留原 human guard；同时 P50 的真实后续 H raw guard 也被实际执行验证。

## Credits、状态与验证边界

当前没有 certified eligible task provider，实验实际/原模型 rollout 始终 **c_T=c_R=0**；不把 raw signed P_task 当返还。可复用 cap 在 stable/valid 非负 eligible 输入下测试：weak side 0.5–5 N fade，high side 13–15 N full→zero。任一 start/end Fn>15 N 全 fast interval zero；Fn≤0、separation、first-contact transient、SEARCH/uncertain validity zero。所有正 credit 例子都只是独立单元输入，未用于实验通过。P_a=τ_actuator·qdot；p_H=−f_H·J_H qdot；E 的 signed ΔUg、upper spill 和 H 的 paid refill 均保留原口径。

新 clock、hysteresis/dwell、积分状态可序列化并进入 controller hash；闭合 native runtime 实际重算 nominal，并逐子步核对 physical/account trace 后事务提交。native advisory flag 进入 prefix/backup FastLimits 和 route configuration identity；actual ledger policy mismatch 在执行前拒绝。保留 model/hand/reference/queue drift guard，不能挪用旧证书给新的参考状态。

零 credit 只避免依赖未认证接触耗散来补 E；它不让 impact dynamics/backup 变成 model-free。此处仍是同模型、已知输入的有限模拟证据，不能外推到硬件/未知碰撞/实时运行。

## Tests / artifact readback

- 适用回归 **177 passed**；最终 focused **10 passed**，有重叠，不相加。内容包括 native/affine row separation、缺失/非有限 force evidence、独立速度/slew failure、credit cap、SEARCH/hysteresis/phase retention/reentry/floor、policy identity mismatch、legacy exception 和 H guard。
- 首轮 regression 保留 **140 passed + 1 missing ignored plan fixture failure**；测试改为缺少 ignored plan 时读 tracked PLAN 后通过。更早 focused fixture 曾误用固定 period 的 phase bound，已改为按真实 period 检查；失败日志亦保留。
- 初版 `optin_initial` 的三个模拟都保留；后续修复 reentry force-ramp continuity 和 evidence/floor/diagnostics。最终结论仅以 `matched_final` 为准，初版不重标为最终版。
- `RESULTS.json` / `cases.csv` / `readback.json`：7 个实际 simulation runs，含三初版、三最终版、一 legacy control；逐 case hashes、源码对齐、candidate failures、contact events、high-Fn spans、actual TCP、bank/power/credit 读回。
- `native_stress_final/result.json` 和 `actual_native.npz`：独立 native acceptance/actual-dispatch/negative fixtures。`regression_final.log`、`focused_final_r3.log`：测试原文。

## English summary

Both fixes are implemented behind an explicit opt-in. The historical P50 rejected torque is now actually executed with the identical 15.015019983 N endpoint; measured force peaks at 15.354683 N and returns below 15 N after 0.328750 s. A genuine human-bank guard still brakes and reaches Yield. Both low-contact cases execute SEARCH, retain phase, reacquire and restore nominal rate with measured robot motion; S4_D1 repeats SEARCH once. All integrated credits remain zero. Legacy control is bit-identical to its archive. These are finite same-model simulation results, not a force-limit/hardware/global recovery guarantee.
