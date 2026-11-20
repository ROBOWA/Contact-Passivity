# S3 saved-backup recontact diagnosis / 同一备份分支重接触诊断

**结论：这次冲击被同一条备份的原生证书准确预测，并在 native upper-force
advisory 规则下允许通过；不是该备份漏掉或低估了 61.118726 N 峰值。**

**English:** The same saved backup predicted the impact exactly and admitted it
under the selected native-advisory upper-force policy. The rejected hypothetical
Track node is a different branch. Offline enforcement of the 15 N native force
test alone would reject the saved first Brake interval; no alternative policy
was executed.

本轮仅诊断。起点 C `652166e5bec27ca94bc9f651db9fe01b47e92eca`；模拟源仍为
`ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3`，证据审计 `eb77aefb…`，A 固定祖先
`7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96`。全部 157 个冻结模拟/runner 源与
ee50a5c、当前 C 相同；原始研究和视频产物未改动。未改控制器、策略、保护、权重、
优先级或预算，未运行新的闭环实验。

## 哪条备份，何时执行

原始证据位于
`results/track-compliance/outputs/force_field_v1/behavior_pairs/runs/S3_normal_ON/`。
以下 tick 和数组索引均为 **0-based**。

- `brake_search.json` 的 `time_s=62.519000000207505` 记录、`blocks.json[137]`
  和 `ticks.json[1640:1650]` 确认生产点是 **62.519 s / Track tick1640**。
  源状态 SHA256：
  `d7526cdf5ee066aceb465100299adefc1108485bc37d0761f073ed45867e2e17`。
  队列 SHA256：
  `9ee81394369b0e4e920c4a36ef105c5260803d5b727dd59b23f9e55e292058d2`。
  配置 SHA256：
  `1915e1191368fa746bc4c6c5e4bae2cd5180bec95b4e972867b1957566b6b3b2`。
- 原调用产生 10 个 Track 命令，然后 1 ms Delay、240 ms `yield_damping` Brake、
  2.5 s fixed Yield，共 2751 个 fast steps，原生有限证书到约 65.270 s。
  .08/.12/.16 s 候选因终端关节速度未降到 .03 rad/s 以下而拒绝；.24 s 通过。
- **62.529 s** 新提案在假想 **62.530 s** Track 节点 QP hard-affine infeasible；
  该假想节点未执行。此前的证书保留。实际 tick1650 / 证书命令10 执行 `Delay`，
  七个扭矩分量均等于最后一个实际 Track 命令；tick1651 / 命令11 从 **62.530 s**
  执行首个 stored Brake 命令。峰值在该命令的 substep3：原生数组索引6607 /
  证书原生索引47，**62.530750 s**。
- 原证书实际覆盖到 **62.829000000208985 s** 之前：Track40、Delay4、Brake960、
  Yield236 个原生行，共 **1240 行 / .310 s**，对应证书命令0:310。
  `blocks[138:141]` 从 .529/.629/.729 s 各执行100个 fast steps。
  Yield 从62.770 s开始，证书仍为同一张；62.829 s才由 `paid-recover-plan`
  接管（仍处于 Yield/RefillWait，新的索引0）。.830/.840 s各支付30 µJ，.850 s
  再支付8.2010265 µJ并开始 Recover。后续账户原点和证书版本不能冒充旧证书。
  `reserve_order=164` 是延迟 reserve 消息序号，不是证书 ID。

## 原生时间、几何和接触相位

`tool_tip` 是半径 **.009 m** 的球，`tabletop` 顶面 z=**.15 m**，静止，外法向
为世界 **+z**。表中的间隙 `g=z_sphere_center-.009-.15`：正值分离，负值穿入。
球中心投影在桌面矩形内部；逐点与 `mj_geomDistance` 符号距离一致至1e-12 m。
闭合速度 `c=-n·(v_sphere_center-v_table)`，正值向桌面；球的转动不改变该法向速度。
显式碰撞 pair 的 margin=gap=0，故这里没有额外接触裕量偏移。

原始 `physical_log` 的 q/qvel、human point/force 是 **t 时刻积分前**的量。
`Fn` 在 `mj_step2` 后读取，但接触几何/约束解属于该步的积分前状态 t；
证书 `trace.q/v` 是 `t_end` 状态，必须对齐 raw `q_end` / 下一行 qvel。
`Fn_end` 则是在积分后状态、继续保持当前扭矩时单独 `mj_forward` 的**非线性**求值，
不是 affine forecast，也不保证等于下一控制间隔换扭矩后的实际 Fn。

下列 Fn 的**原证书重建值与实际值完全相同**；整段人力均为0。

| native t s | 实际模式/证书阶段 | g mm | c mm/s | 实际=证书 Fn N | held-torque Fn_end N |
|---:|---|---:|---:|---:|---:|
| 62.519000 | Track / Track | 1.553081 | 136.351652 | 0 | 0 |
| 62.529000 | Brake / Delay | .222346 | 129.074642 | 0 | 0 |
| 62.530000 | Brake / Brake | .093825 | 128.124224 | 0 | 0 |
| 62.530500 | Brake / Brake | .029903 | 127.693129 | 0 | **61.118726** |
| 62.530750 | Brake / Brake | **−.001977** | **127.478087** | **61.118726** | 60.231986 |
| 62.531000 | Brake / Brake | −.033216 | 124.915760 | 60.113603 | 59.268793 |
| 62.547250 | Brake / Brake | −.981209 | 10.607958 | 14.918168 | 14.407576 |
| 62.550250 | Brake / Brake | −.995978 | .403292 | 10.609508 | 10.191753 |
| 62.560000 | Brake / Brake | −.893768 | −17.877317 | 1.482780 | 1.276216 |
| 62.770000 | Yield / Yield | 1.224367 | −.911216 | 0 | 0 |

第一条原生 tool/table 接触和第一次 >15 N 同时发生于62.530750 s：
`contact.dist=-1.9765347845941e-6 m`，`includemargin=0`，`efc_address=0`，
接触坐标法向力61.11872621449434 N；经 TaskMeter 的几何顺序/符号转换后为世界向上
桌面对机器人的 Fn。相对15 N的 margin 为 **−46.11872621449434 N**。
所有66条超限行位于 `[62.53075000020756,62.54725000020764)`，共 **16.5 ms**。

不仅回放如此：**原始已保存** `native_interval_over_15` 在62.530000 s这个控制间隔
已为 true；原始62.530500 s行的 `native_Fn_end_N` 就是61.11872621449434 N，
`native_Fn_end_margin_N=-46.11872621449434`。该字段由原证书 trace 在实际私有执行
完全一致性检查后附加。62.530750 s的 held endpoint 为60.231986 N，下一控制边界
62.531000 s换扭矩后的实际值为60.113603 N，二者不应强行合并。

## 为什么接受，以及为什么接近桌面

**接受原因：** 原配置 `native_force_upper_advisory=true`。`hard_values` 仅在
native truth 且非affine时省略 `force_upper_N`、`force_endpoint_upper_N` 两组上限
verdict，仍计算并保存 Fn/Fn_end；其余既有硬行、幅值/slew、账本、Yield入口检查保留。
Track QP 的 `linearize(...affine=True)` 仍包含15 N行，但**不是 stored Brake 的接受门**。
本备份采用原模型非线性整段 native certification；未调用该备份的affine QP门。
拒绝的62.530 s假想 Track 分支和它的56.730947 N模型端点预测不能当成本备份预测。

离线仅在**同一已存 trace**上重新评价 force verdict，保持原1e-7 N容差，首次 Brake
命令11的 `force_upper_N:3` 和 `force_endpoint_upper_N:2` 均超出46.118726 N。
所以若只问“该原生15 N硬测试会不会拒绝这条已存命令”，答案是**会**。
这不是更改运行策略、重新规划或闭环替代试验。

**接近原因：** 62.529 s时已有.222346 mm间隙、129.075 mm/s法向闭合速度；局部恒速
`g/c` 约 **1.722616 ms**（仅运动学外推）。1 ms Delay后间隙仅.093825 mm，
首个 Brake 的.75 ms内仍以约127.5 mm/s闭合而接触。Brake是固定
`bias-20*M*v` 阻尼策略，经原幅值/slew交集实现，不是瞬时速度复位；首个Brake命令的
joint1–6均触及slew边界。因此轨迹显示，既有闭合运动在有限阻尼命令作用下继续到桌面。
接触力来自MuJoCo有阻尼的原生软接触约束解（pair solref [.02,1]、solimp
[.9,.95,.001,.5,2]及完整动力学），不能用2 µm穿入量单独倒推出静态弹簧刚度。
本诊断不把延迟、slew或某一个扭矩分量单独认定为必要/充分原因。

该时段human force=0，最后10个Track命令的field成本也已整体 inactive，Brake不调用
field目标。因此峰值时并无直接活动的field力跟踪成本。但更早的ON历史改变了到达状态，
不能据此否认历史影响，也不能把峰值唯一归因于新目标。便宜的冻结OFF同钟核对：
62.530750 s OFF仍在Track，Fn=**5.209026 N**、g=−.131059 mm、c=−.065912 mm/s，
已处于缓慢分离的接触状态；它不是相同状态下关闭目标的反事实。

## 调用路径和检查边界（ee50a5c源，当前未改动）

| 位置 | 关键路径/字段 |
|---|---|
| `continuous_demo.py:225-295,551-556` | `ContinuationCache.build`；源snapshot/controller/queue/config绑定；`certify_route`完整native终止验证；search日志 |
| `recovery_certificate.py:340-371` | 一次Track队列→`common.plan`→拼接terminal commands/snapshots/trace |
| `common_brake.py:246-280`；`compliant_yield.py:27-45` | Delay→固定piY Brake请求→原幅值/slew映射；`.03 rad/s`入口门在`common_brake.py:282-296` |
| `dual_fast_step.py:218-258,285-315,374-385` | 原生分步Fn/独立Fn_end、native advisory分支、affine保留上限 |
| `continuous_demo.py:578-588,313-325` | 新提案失败→保留旧cert→`suffix_chunk`；不运行新的Brake QP |
| `demo_supervision.py:54-86`；`recovery_certificate.py:125-190` | `route_verifier`检查证书/阶段/状态/时钟，不是重做整个动力学验证；实际boundary/model/payload绑定仍需检查 |
| `demo_runtime.py:267-319,409-442,445-497` | prepare exact boundary/identity；私有native逐行重执行，q/v/扭矩/人力/Fn/账本必须与cert相同，再guard+commit；**不是无条件重放**，但没有新增15 N reject门 |
| `dual_ledger.py:227-255,285-324`；`demo_runtime.py:428-432` | pre/post相位，原始行字段；将原cert的Fn_end诊断附加到实际行 |
| `continuous_demo.py:447-458,414-436` | .829 s recovery证书替换，后续paid account rebase；与冲击前的证书身份分开 |

## 重建证据和剩余边界

从原始已捕获的62.179 s augmented snapshot因果回放实际命令，恢复包括不在
`mjSTATE_INTEGRATION`中的前一执行 actuator force。生产点状态hash匹配，重新调用
**原** `ContinuationCache.build`，原search的源状态、配置hash、全部候选结果和数值
逐字段一致；归档native模型语义hash
`e000a2f824c8ded27174cfe5015ecd4ba345367ccdf3c7a7d59d75d1ed987d3f`一致。
1240行的t、q_end、v_end、扭矩、Fn、原始Fn_end、人力/点/速度及E/H的最大误差
**全部恰为0**；原始Yield入口snapshot hash也一致。额外instrumentation仅读取同一
native `mj_step2`前后几何/接触，不改变其状态或动作；所有重放trace逐值相同。

完整原始证书对象/未执行未来trace和进程局部object ID/nonce未单独序列化，因此不声称
比对了原证书整个内存图。unused suffix是精确同源重建，不是实际执行证据。
62.829 s之后换证书；把旧证书原账户延伸到.830/.840 s会产生已知支付差额，不能当作
预测误差或用放宽容差掩盖。初步诊断中对此范围的断言失败和脚本导入整理错误日志均保留；
最终比较按原证书真实生命周期划界。此处actual是冻结的同模型模拟执行日志；零误差也符合
运行时强制native parity的设计，不是独立硬件验证。

新增产物根：`results/track-compliance/outputs/force_field_v1/s3_recontact_diagnosis/`：
`DIAGNOSIS.json`、`ORIGINAL_RECORDS.json`、`ALIGNED_NATIVE.csv`、`SELECTED_ROWS.json`、
`RECONSTRUCTED_CERTIFICATE.npz`、`INSTRUMENTED_NATIVE.json`、`OFFLINE_FORCE_ONLY.json`、
`ALIGNED_EVENT.{png,pdf}`、生产点snapshot及最终MANIFEST/VALIDATION/COMMIT/RECEIPT。
CSV覆盖完整原证书实际使用区间，几何/contact列是明确标注的重建值，Fn_end/interval标志
另有原始已存字段。精确输入/源/配置/状态/动作和产物hash见这些文件。

复现命令（C根目录，现有环境，无源码补丁）：

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. \
/Users/carl/code/contactPassivity/.venv/bin/python -B scripts/diagnose_c_s3_recontact.py
```

日志 `results/track-compliance/logs/s3_recontact_*.log`。独立CSV/NPZ/JSON读回及原件hash
检查结果见VALIDATION；未重复无关全量测试。审计提交与模拟源分开记录在COMMIT。
Request `track-c-s3-saved-brake-diagnosis-20261120-01`；task
`6e363bb4-d4fc-45ce-8edb-10e82f25ab91`；turn
`01a1f7b8-69da-73b1-919d-431dc0563e9e`；session
`01a1f63b-981f-7361-b0d2-6662ddf847fa`，project research。诊断到此，不修复。
