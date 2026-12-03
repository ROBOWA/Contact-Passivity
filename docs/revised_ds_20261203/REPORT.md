本次已在独立新版 nominal DS 中完成12个实际 KUKA 冷起工况，每个24s、96000个原生控制/DAQ间隔，共1152000个最终评估间隔。QP、Brake、tank均未接入。

入口与公式绑定：`kuka_table_sim/revised_normal_ds.py:RevisedDS.query` 实现用户提供 RSS_Stage1_Methodology_DS_Updated.pdf §I-A(1–3) 的几何场、双向限速δc、当前状态法向模型FF及实测切向阻力FF；`commit`只结算同START相位、END可用的腕部FT，β与μ各自投影/滤波。PDF原件未提供，不声称核验其文件哈希。

配置：`configs/revised_ds_20261203.json`。圆心[.55,0]m、R=.080m、v*=.010m/s、κ=6/s；dn=dT=400Ns/m、kδ=80/s、法向速度±.006m/s、δc速限双向.0008m/s、Lb=.00004m、目标深度[0,.001]m。模型km=38000N/m、cm=40Ns/m，β±6N/τ=.15s/创新±4N。Fref确认后2N→10N的2s quintic；模型预测clip[0,15]N。rho在5ms（模型与预载差<=.5N）或50ms平滑交接。模型项是an*Fn_hat，空中严格零；Fn_hat预测本身可在空中非零，不能混为实际FF。

运行选择：原生与控制均250μs(4kHz)，CSV只每4步取一行(1kHz)，全部原生值保存在native/*.npz。这样实际每个START都重新求当前状态模型项；不声称复现旧1kHz名义轨迹。姿态固定wxyz=[0,0,1,0]、2Hz/full6D Lambda、I=300及20/300积分上限；posture仍用模型home和原增益，但R2改成精确动力学零空间，见下述必要修复。补偿只加一次qfrc_bias。

真实plant：同一KUKA/工具/平面，工具球半径9mm、平面z=.15m，初始gap=7.999161mm、qdot=0，固定IK seed27112026。显式Fn=max(0,kδ+cδdot)且δ>0；Ft=-.15*Fn*tanh(||sT||/.002)*sT/||sT||，在球底实际材料点作用。已删除单个tip_tabletop原生pair并关闭tool_tip mask，其他碰撞检测保留。所有工况均为同类显式KV，matched绝非默认MuJoCo solref软接触的“严格匹配”。

感知：本地FTSensor实际读取ft_force及同拍site frame/cacc，按-R*S-mg+sum(m*aCOM)补偿；支持子树只有ft_sensor/sphere_tool。人力在上游link6、local[.052502078891799,.07008914343255171,.005654805746720813]m，按外力和绕COM力矩施加，因此不把直接人力误作桌面反力。噪声为每轴.01N、PCG64 seed3122026、固定原生索引；ideal COM加速度/工具惯性精确已知是仿真假设，不是硬件DAQ证明。表面真力只进评分/监测，不进控制估计。

稳态固定窗口20–24s，每项16000原生样本；误差均对真实10N，Fn_hat误差是同START预测对plant真力。

|工况|plant k N/m|c Ns/m|β|真实Fn均值 N|力误差RMSE N|Fn_hat误差RMSE N|最终β N|
|---|---:|---:|---|---:|---:|---:|---:|
|matched_beta_on|38000|40|on|9.998456|0.001672|0.000276|0.000075|
|stiffness_minus30_beta_on|26600|40|on|9.998452|0.001676|0.000303|-4.284537|
|stiffness_minus30_beta_frozen|26600|40|冻结0|12.599350|2.599350|2.400650|0.000000|
|stiffness_plus30_beta_on|49400|40|on|9.998459|0.001671|0.000264|2.307172|
|stiffness_plus30_beta_frozen|49400|40|冻结0|9.583662|0.416338|2.211614|0.000000|
|damping_plus100_beta_on|38000|80|on|9.998456|0.001672|0.000275|0.000074|

−30%冻结β是明确负结果：Fn约12.599N、达不到10±.5N稳定带，且模型15N上限/法向速度上限活跃，不能按未饱和线性支解释；+30%冻结约9.584N，虽然进入±.5N带，仍有−.416N偏差。β-on两侧均接近10N，但只证明本操作压深附近的偏置补偿，不能由一个β宣称识别了真实刚度/阻尼。独立阻尼+100%是低法向速度运行，不是强瞬态阻尼鲁棒性认证。

保持接触的人推：同一link6点，8.0s起world+z峰.8N、.3s rise/1s hold/.3s release(9.6s结束)；11.0s起world[1,-1,0]/sqrt2峰1.5N、相同包络(12.6s结束)。matched及−30%均保持真实接触。法向段真实Fn最低约9.044/9.003N，TCP最大抬升25.22/37.56μm，人作用点最大抬升37.86/49.18μm；两者并不混用。Fn恢复确认END=10.100/13.100s，均为松手后.500s连续带确认。此法向工作点仍相当硬：微米级让位，不称大幅顺从。1.5N反向施力没有使速度反向，原阴性覆盖结果保留。

反向补充pair：依据保存状态局部Jacobian等效力映射(仅推断)，预先固定8N world[1,-1,0]/sqrt2，11s起.3/1/.3s，于12.6s松手，matched及−30%两次独立冷起。与各自无扰动初始0–11s全部78列逐位相同。两项实际反向累计1.2955s、最低速度−9.669/−9.666mm/s；反向FF全0N，反向期间μ仍有4918个有效更新。松手后11.4s连续正向、Fn8–12N接触擦拭，原生实际速度左矩形积分约93.05mm；不是指令轨迹。

拉离：两工况均world+z14N，10s起.5s rise/.25s hold/.5s release，11.25s完全卸力。

|工况|Fn=0且gap>1e−7区间 s|持续 s|最大gap mm|真实重触 s|确认重入可用 s|重新应用10N s|回力确认END s|松手后确认 s|
|---|---|---:|---:|---:|---:|---:|---:|---:|
|lift_release_matched|10.22725–13.95000|3.72275|18.7771|13.95000|13.99000|15.99000|16.09000|4.84000|
|lift_release_stiffness_minus30|10.21750–13.96300|3.74550|18.8559|13.96300|14.00325|16.00325|16.09000|4.84000|

分离期间β/μ更新数均0，数值逐位保持；δc限速回52.6316μm预载目标，rho由1降0、Fref回2N，an*Fn_hat全0。确认重新接触后β先恢复，μ在载荷/滑移重新有效时约14.86675/14.87450s恢复。每项仅初触/一次退出/一次重入，共3次开关，无额外抖动。重触后Fn峰10.00215/10.01547N。空中法向指令峰约14.074N、最小约−.668/−.628N，确有对抗和制动，并非“撤去全部反力”；几何离面/重触当步指令差分别−.01434/−.07725N和−.03523/−.07797N。20ms邻域最大差见完整JSON。恢复需4.84s，不能声称3s内恢复。

没有挑走失去接触：从首次真正应用10N起的整段时钟(包括后续air/preload/reload)真力误差RMSE为4.5211/4.5387N；另报告所有原生Fn−当拍Fref、固定8–16s窗口以及末稳态误差。丢失与重新加载是任务行为的一部分，不用最终稳态数字覆盖。

μ独立保留：真实材料μ=.15，plant有效比率=.15*tanh(speed/.002)。原生更新使用实际底部材料点Jc与同START腕FT，不依赖human标签、chi或径向输出门。材料/有效μ两种误差与各自有效数均在JSON中；点估计没有验证下界，不产出tank credit。切向FF只由实际测得的反向阻力计算，绝不使用μ_hat*Fn_hat。末稳态擦拭速度约8.13mm/s而参考10mm/s，半补偿并不承诺消除全部速度误差；RMS径向误差约.00186mm，24s约.37圈，未做整圈或硬件论证。

执行保护与边界：每个START/END检查有限性、原模型关节位置/2rad/s速度、工作空间、Fn<=15N及其他原生碰撞，实际交付torque==command。每个最终工况无幅值饱和，仅开头3个原生间隔有slew限幅；全部raw/limited/command/actual/previous保留。slew以预先指定的重力补偿初始力矩作为起点，不能解释为从0Nm硬件上电的slew验证。随后每步使用真正上一步实际力矩，预算rate*250μs。预测Fn_hat和β/μ/δstar的投影是控制模型定义，不是对真实q/v/接触力的裁切。

调试与旧结果：matrix_attempt01由generalized qfrc_applied路径错误导致腕FT无法看见桌面力；匹配24s和−30%部分前缀保留，标记INVALID_MEASUREMENT_ADAPTER_ABORTED，SIGINT退出130，绝不纳入最终指标。R1(matrix_attempt02)实际传感已正确但继承的正则化nullspace向法向泄漏，匹配稳态9.720N。8个静态保存状态的力平衡闭合误差<1.6e−14N，识别约.239N向上posture贡献；R2仅对新runner使用精确J M^-1 tau_post=0投影，保留home、增益及2Hz姿态法。原R1代码及全部10个真实结果保留，未改旧入口。FIRST_TEST_FAILURE保存首个bit-zero测试中的1e−40N浮点残差，后续只调整测试容差；最终18项PASS(含已有FT COM加速度有限差分核查)。

完整数组审阅：FINAL_CLOSED_AUDIT_ENRICHED.json和REVERSAL_CLOSED_AUDIT.json逐位检查q/v相邻链、整原生tick、FT availability、固定noise hash；独立向量式重算β/μ更新(含有效零增量)、测力FF公式、空中FF为0和实际slew。未运行QP/Brake/tank；这些不是外部独立审稿人的正式PASS。两个PNG已经视觉检查，未生成视频。

原始路径：
`/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/revised_rss_ds_20261203/matrix_attempt03/`：10个工况，每项`command.csv`、`native/chunk_*.npz`及manifest、INITIAL/FINAL/SCENARIO/summary/METRICS JSON。
`/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/revised_rss_ds_20261203/reversal_pair_attempt01/`：反向补充2工况，同格式。
`/Users/carl/code/contactPassivity/results/worktrees/track-compliance/docs/revised_ds_20261203/DECISIVE_METRICS.json`：12工况完整数值、前缀一致性、存储与失败索引。
`/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/revised_rss_ds_20261203/matrix_attempt03/force_gap_modes.png`：完整主矩阵。
`/Users/carl/code/contactPassivity/results/worktrees/track-compliance/docs/revised_ds_20261203/DISTURBANCE_DIAGNOSTICS.png`：拉离/反向场景力、gap/速度、actualhuman/FF。

复现（目录必须全新；本轮不再运行）：
```sh
cd /Users/carl/code/contactPassivity/results/worktrees/track-compliance
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.revised_ds_experiment \
  --config configs/revised_ds_20261203.json \
  --out results/track-compliance/outputs/revised_rss_ds_20261203/reproduction_unique

PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/Users/carl/code/contactPassivity/.venv/bin/python -B -m scripts.run_revised_ds_reversal \
  --config configs/revised_ds_20261203.json \
  --out results/track-compliance/outputs/revised_rss_ds_20261203/reversal_reproduction_unique
```

版本：运行启动时HEAD=d9235cc(原C分支)加SOURCE.json内逐文件SHA固定的新文件；冻结commit只记录相同源码字节，不倒称运行前已存在该commit。Python3.13.5/NumPy2.5.4/MuJoCo3.15.0，BLAS/OMP单线程；无外网、硬件或其他worktree修改。所有本次结果含早期负结果约4.242GB分配量，原始数据不删除不改写。
