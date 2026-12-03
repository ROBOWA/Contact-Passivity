已按用户纠正完成Contact-gated open-loop DS三种plant的实际冷起，24s/96000间隔各一条。旧c79位置弹簧基线不符合这一定义；旧图/旧结论/原始数据完整保留，但不能继续用来支持本轮纯几何基线比较。

本轮只新增3条冷起，另外9条新版0/.5/1轨迹经源码、配置、模型资产、初态、噪声、原生chunk哈希和时钟核对后复用；所有20–24s数值逐项匹配旧已审计9格至1e−12。没有重跑9格，未触发或运行辅助接触初态。没有联络A/B/D或Original。

精确定义（SI，n世界向外）：
```text
s = table-to-tool-bottom signed gap = -float(geometry.delta)
a_c = float(s <= 0.0)  # binary64 raw; +0 and -0 included, no epsilon/snap/rounding
a = (pi/2)*tanh(max(s,0)/.004)
psi = cos(a)
v_geo = psi*v_wipe - .003*sin(a)*n
v_wipe = .010*(n cross er) - 6*(r-.080)*er
v_cmd = v_geo - a_c*(10/400)*n
Fcmd = 400*(v_cmd-v_TCP)
```

几何法向速度先按±.006m/s限幅；它实际不超过.003m/s。随后加接触偏置.025m/s，绝不再被几何/新版穿透速度上限裁掉。s<=0时sin(a)=0精确成立，因此Fn_inward=400*(.025-delta_dot)=10-400*delta_dot；法向速度阻尼保留，没有K_delta、delta_ref、beta、法向模型、2N preload、额外10N、力误差反馈或切向FF。

只借用历史c79fc05 unified_contact_core.nominal:284–305中的几何sin/cos场及va=.003、La=.004，改写为数值稳定的等价形式：避免cos(pi/2)残量制造隐含常速。未取用历史法向弹簧或该旧控制器的其余力/估计部分。ContactGatedDS独立query没有读取F/T或plant真力；10项纯测试涵盖毒化force/model输入、幂等、正负零/正间隙边界、无深度弹簧、完整D(v_cmd-v)和限幅顺序。其独立FT监视器只保留所有方法共有的姿态积分许可，不能控制a_c或平移输出。原生日志的模型/估计零字段只是共享logger占位，本baseline不实现这些估计。

共同条件：原4kHz/250us KUKA、显式KV(k=26600/38000/49400N/m，c=40Ns/m)、mu=.15及2mm/s滑移正则化，R=.080m、名义10mm/s、中心[.55,0]m、同一姿态2Hz/动力学补偿/精确posture-null投影/幅值与slew和物理保护。Fn=max(0,k*delta+c*delta_dot)仅delta>0，底部材料点施力且无重复原生tip-table力；同一cold q、qvel0、gap7.999161448663583mm、同一seed3122026/.01N轴噪声。人力为0。腕部FT为现有精确惯性补偿，理想COM加速度假设不等于硬件DAQ认证。

几何接近/实际建触：理想一阶s_dot=-va*sin((pi/2)*tanh(s/La))近桌面为-1.178097245*s，所以理想运动学有渐近问题，不能保证有限时刻建触。本次真实7DOF轨迹在START7.0295s确实进入负gap；前一START7.02925s gap=+2.868719983784e−10m、delta_dot=7.492838638126e−6m/s，几何向内参考只有3.379631109848e−10m/s，控制命令反而约−.002997N向外制动。其END gap=−1.587369458100e−9m；下一START按纯几何规则打开bias。实速度不等于理想几何速度，闭环惯性/耦合下实际发生穿越，但不能据此保证所有初态有限时间建触。没有重设状态或强行注入力，三条轨迹zero-gap样本数都为0，不是靠恰好舍入到0触发。三个air前缀q/v/gap/actual_tau逐位相同。详见CONTACT_BOUNDARY_WITNESSES和AIR_PREFIX_IDENTITY。

每步核对：空中偏置严格0、接触严格.025m/s；完整Cartesian D(v_cmd-v)与实际名义输出残差<=1.1e−15N。接触处raw法向命令约10N跳变，实际执行仍经过原关节slew保护；每组12个slew受限间隔，其中触桌后50ms有11个（不是新法向速度裁切）。无幅值饱和、无物理保护违例。未做QP/tank/Brake。

固定统计：steady20–24s共16000原生样本；共同3.5–24s82000；whole0–24s96000；另按每条首次已记录s<=0的START对齐后2s共8000。每窗口均报告全时钟及严格物理loaded=(delta>0 and Fn_true>0)子集，空中分列。没有加载样本则contact指标null/NA，不能填0或声称接触稳态。本次12格20–24s均16000/16000加载。

速度投影ell=v_wipe/|v_wipe|，signed=ell^T P v_TCP。共同擦拭任务参考|v_wipe|约10mm/s；另将对应几何参考psi*|v_wipe|的air/all RMSE分开给出，不用FF后的内部速度作目标。接触时psi=1，主表两种参考一致。所有完整48个固定/对齐窗口在WINDOW_METRICS.csv；参考补充没有改任何主表数值、窗口、mask或控制。

|Plant|模式|Fn mean N|Fn RMSE N|signed speed mm/s|速度RMSE mm/s|
|---|---|---:|---:|---:|---:|
|minus30|contact_gated_open|10.000042436|0.000176104|6.264988872|3.735013427|
|matched|contact_gated_open|10.000042481|0.000176121|6.264987575|3.735014724|
|plus30|contact_gated_open|10.000042505|0.000176131|6.264986876|3.735015423|
|minus30|new_0|10.000270341|0.000317126|6.264338054|3.735664201|
|minus30|new_50|9.998452134|0.001675568|8.130634912|1.869375556|
|minus30|new_100|9.993439595|0.006686409|10.008804388|0.011341625|
|matched|new_0|10.000271176|0.000317774|6.264338476|3.735663779|
|matched|new_50|9.998456209|0.001672488|8.130635615|1.869374854|
|matched|new_100|9.993449213|0.006677554|10.008809030|0.011345366|
|plus30|new_0|10.000271765|0.000318257|6.264338286|3.735663970|
|plus30|new_50|9.998458664|0.001670832|8.130635323|1.869375146|
|plus30|new_100|9.993454955|0.006672350|10.008811873|0.011347594|

纠正后基线的稳态力在三个刚度下均约10.000042N/RMSE.000176N，比新版0%、50%、100%的法向稳态误差都小。这轮不支持新版在刚度失配下稳态力更优；上一轮约.1/.06N的基线偏差来自不适用的旧位置弹簧定义，不能转移到本基线。接触恒定力注入本来就使静态平衡Fn近10N，位置随plant柔度调整，不依赖预设delta_ref。

|Plant/方法|首接触s|峰值N @s|10±.5进入s|连续.5s确认END s|全24s加载占比|触桌后2s Fn RMSE N|
|---|---:|---|---:|---:|---:|---:|
|minus30/contact_gated_open|7.029500|11.163466 @ 7.087500|7.110250|7.610250|70.710417%|0.874629|
|matched/contact_gated_open|7.029500|11.831669 @ 7.075250|7.097000|7.597000|70.710417%|0.809209|
|plus30/contact_gated_open|7.029500|12.353188 @ 7.068750|7.115250|7.615250|70.710417%|0.771468|
|minus30/new_50|1.037000|10.016423 @ 3.035500|2.662750|3.162750|95.679167%|5.135832|
|matched/new_50|1.037000|10.002977 @ 3.075750|2.676000|3.176000|95.679167%|5.148008|
|plus30/new_50|1.037000|10.002629 @ 5.409500|2.683250|3.183250|95.679167%|5.142718|

基线各只有1次几何开关（进入1/退出0），首次接触后16.9705s持续加载，steady占比100%。新版首次接触1.037s，随后22.963s持续加载。不同方法从触桌到目标力的加载方式不同：基线直接10N偏置、新版2N preload再缓升；故新版触桌后前2s回力RMSE较大，而全0–24s因更早建触其误差较小，不能混用对齐时钟来选结论。

新版的可见收益是本工况更早建触和较低峰值，以及实测阻力FF提高切向速度：0%仍约6.264mm/s、50%8.131、100%10.009；100%轻微超速且normal残差更大。不是全指标占优，也没有在本任务调增益/波形来改善结果。有限24s、单噪声种子/n1，不是硬件、统计显著性、完整圈或全局稳定性证明。

原始新数据：/Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/contact_gated_open_loop_20261203/attempt01；9条复用原路径及hash见RAW_INDEX.json，无raw复制。主图RSS_STAGE1_CONTACT_GATED_COLD.png/pdf精确使用新标签；完整冷起曲线COLD_FORCE_GAP_SPEED.png；机器表NUMBERS_12.json、SUMMARY_12.csv、WINDOW_METRICS.csv。原偏置轴图保存在figure_revision0，正式图仅修正轴完整数值，未改数据。

实际入口源码commit 8a600b1868c699ca7c61a723655e8f1483a3520d；PID 1483 / Thu Dec  3 15:30:21 2026，观测OSexit0，墙钟73.70910000801086s。新原生288000，复用864000。12项新纯测试通过，模型构造/物理步0；只读后处理曾误用缺NumPy的系统Python、以及bit-equating展开表达式400*(.025-dd)与10-400dd失败(最大1.78e−15N舍入差)，两份原失败及修正均保留；仿真/控制没有为此重跑或修改。

实际命令（既有目录会拒绝覆盖）：
```sh
cd /Users/carl/code/contactPassivity/results/worktrees/track-compliance
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.contact_gated_comparison \
--out /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/contact_gated_open_loop_20261203/attempt01
```

未来复现（本轮未执行，会只改输出路径，科学参数不变）：
```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/Users/carl/code/contactPassivity/.venv/bin/python -B -m scripts.reproduce_contact_gated_comparison \
--out results/track-compliance/outputs/contact_gated_reproduction_unique \
--report-dir docs/contact_gated_reproduction_unique
```

测试原命令：同venv/env使用`-m pytest -q tests/test_contact_gated_ds.py --basetemp results/track-compliance/outputs/contact_gated_ds_pure_test_tmp`（10通过）及`tests/test_contact_gated_reporting.py --basetemp results/track-compliance/outputs/contact_gated_reporting_pure_tmp`（2通过）。复现时basetemp必须选全新专用路径，不覆盖已有用户目录。

图和CURVES_100HZ.csv.gz为固定每40原生步的100Hz抽样，仅供绘图；所有统计、峰值和开关使用4kHz原始数据。没有额外抬离扰动，s>0卸载分支由纯测试验证，不能把本次无退出轨迹称为独立拉离恢复实验。

本轮新原始日志分配269983744bytes(约257.5MiB)，未复制9格旧raw，未删除用户文件。磁盘自由量受其他会话并发影响，不能把全盘变化算作C清理收益；本次保留768MiB最低空间保护。
