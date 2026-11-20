# Stage13 A contact policy fixes / 接触策略修复

此变更仅通过 `stage13_study --contact-policy-fixes` 启用，默认路径保留旧行为。
基线为 `6b62dceb57038b110c29d8154105f8b19ead8207`；历史视频交付提交为
`194dfdc59f9a878607496b91bca95bcbcb7551b6`。本轨审计及匹配实验保存在
`results/track-failure/outputs/stage13_contact_policy_fixes/`。这是有界 MuJoCo
实验策略，不是硬件、未知输入或实时保证。

## 策略与作用域

- **High Fn**：affine predictor/linearization 仍保留 start 和 endpoint 的 15 N 行。
  opt-in 原模型 native replay、完整 prefix/Brake/Yield certificate 和 actual commit
  将该 task tool/table **upper row** 作为 advisory。其余 native force lower、joint、
  workspace、joint/TCP speed、torque、slew、两个 bank、unexpected contact、终端停稳及
  strict Yield power 判据仍保留；没有新增绝对力截止值。native 上限政策写入
  `FastLimits`/route identity，实际 ledger 的政策必须一致，不能在 dispatch 重复否决
  同一 upper-only exception。其他 backup 失败仍阻止提交。
- **Low Fn**：SEARCH 是 nominal controller 内部 phase；supervisory Track 不因弱/无
  task contact 本身退出。circle 使用可序列化的 C2 progress clock，0.1 s 平滑暂停/
  恢复，保留相位、原点和状态历史，不用 wall-clock 跳相位或重开 circle。入口保持原
  `10−Fn>5 N` 连续 10 个 1 ms updates；重获要求 `Fn>6 N` 连续 20 updates。
  通用法向 SEARCH descent/lag governor、4 s timeout、0.03 m search budget、floor
  和 HOLD 保留，ref 越 floor 明确失败。重获时保留 normal jet/position blend，force
  target 继续原有 1 s ramp；Search 时积分不 wind up，LOST taper 保留，重获清 force
  integral。新的参考/clock/integrator 状态仍参与 exact commit 的 controller hash。
- **Credits**：Stage13 没有合法 certified eligible task-dissipation provider；实际和
  native replay 的 `c_T=c_R=0`，`P_a`、signed `p_H` 和 signed ΔUg 的定义/结算未改。
  复用 cap 仅对已认证非负 eligible credit 定义：weak side 0.5–5 N 线性 fade，high
  side `clip((15−Fn)/2,0,1)`，13 N full、15 N zero。任一 start/endpoint `Fn>15 N`
  令整个 fast interval 的 cap 为零；separation/Fn≤0、first contact、SEARCH、未稳定
  或 model validity 未建立同样为零。两个 cap 相乘也不能把 raw signed task power
  或弹性储能释放变成 credit。正 eligible 输入只在单元测试中验证，未在 Stage13
  实验中发放。实际 ledger 只提交已执行事务；拒绝的 proposal 不入账。

## 数据与验证

原历史数据只读；driver 将 anchor/source metadata、site catalog、native model 复制到 A
输出目录，逐项记录 hash。输入仍为同一 material point/world direction、K=120 N/m、
D=15 N·s/m、offset=0.01 m、0.25/0.8/0.25 s envelope；main 与 P50 各用自己的原始
anchor/历史。匹配运行显式使用 `--tcp-speed-policy old-enabled`（0.2 m/s），没有正
Track force lower。extended observation 的时长区别写在 config 中。

`native_Fn_margin_N` 是实际子步的 margin；`native_Fn_end_N` 是**相同 held command**
在该子步端点的独立 native evaluation，不冒充下一控制区间实际施加同一 torque。
`native_interval_over_15` 对整个 4-substep interval 一致，额外记录 eligible/booked
credit、实际 FT detector、reference phase/rate 和 normal blend。fixed/pending/fast
dispatch 同样带 diagnostics。高 Fn duration 用实际 `task_force`，不把预测 endpoint
或未执行 proposal 算成实际超限时间。

`summary.prefix_verified` 在 opt-in 下指**新 advisory policy** 下的 exact prefix；它不
再证明实际 Fn≤15 N。共用 runner 中历史命名的 `Track_force_hard_band` check 在该
模式下检查所选 policy；应同时读取 `native_force_policy` 和实际 force diagnostics，
不可用这个历史字段声称 15 N native hard bound 仍成立。输出审计另列实际 force
band、overage、两个 bank、Search/reentry 和每一个真正的 Brake 原因。

复核命令（需显式新的输出目录，绝不覆盖历史）：

```sh
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -B \
  scripts/run_stage13_contact_policy_fixes.py --out <new-A-output> \
  --cases S4_D2_P50 S4_D1 S3_D3 --maximum-s 2.25 --timeout 900
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -B \
  scripts/probe_stage13_native_force_policy.py --out <new-A-stress-output>
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -B \
  scripts/audit_stage13_contact_policy_fixes.py \
  --out results/track-failure/outputs/stage13_contact_policy_fixes
```

压力 fixture 从正常 15 N nominal control 的物理状态出发，试邻近 normal target，affine
始终为 15 N；它是独立的边界验证，不能冒充 Stage13 的 10 N matched case。完整
backup 必须通过，实际执行区间保存于 NPZ。独立拒绝 fixture 使用原 slew 上限，故意
请求 joint7 0.2 Nm step（原允许 0.15 Nm），只做 native verification，绝不执行或记账。
另有显式 tightening speed 的负例，仅为测试 fixture，未修改实验策略。

所有 failed/intermediate runs 和测试日志保留。`optin_initial` 是首批实现；随后补充了
reentry force ramp 的连续性、缺失 force evidence 的拒绝、SEARCH floor 检查和更完整
diagnostics，最终结果以 `matched_final` 的冻结源码为准。`RESULTS.json` 列出各批冻结
源码相对当前 checkout 的逐文件匹配情况，避免把初版结果重标成最终实现。

## English summary

The opt-in policy retains the 15 N affine target while making only the native
task-force upper verdict advisory through certification and actual dispatch.
SEARCH pauses and restores the nominal circle continuously without converting
contact loss into a supervisor fault. All independent protections remain.
Actual credits remain zero; hypothetical certified-credit caps are unit-tested
separately. Native overage, actual execution, subsequent human-bank guards,
reacquisition, repeated loss and observation censoring are reported separately.
