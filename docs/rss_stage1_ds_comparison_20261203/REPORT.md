已完成12格对照：9条新冷启动、3条逐项核对后复用的50%轨迹。每格仅1条独立轨迹、24s/96000原生间隔；不是16000次独立复现。无中断/物理失败。

基线真实来源为c79fc05edc8be3fc33460f60b40d2a59f1346bcd的4个逐字节复制文件，首次几何DS引入e9bed78949e945689fca6618b1a57eebf8b90af2。实际每个原生间隔调用rss_legacy_ds.ds_nominal.nominal_wrench→ds_direct_track.wrench→normal_request，96000次/基线工况；无nominal_ff_config或normal_adaptation_state。原force PI、账本/QP/Brake没有导入执行。

历史平移控制律（世界外法向n，P=I−nnᵀ）：
```text
f0 = .010*(n×er) − 6*(r−.080)*er [m/s]
Fparallel = 400*(f0−Pv) [N]
u_contact = 10 + 1000*(delta_ref−delta) − 400*delta_dot [N]
v_acq = .0015 + .0025*tanh((max(−delta,0)/.002)^2) [m/s]
u_acq = clip(400*(v_acq−delta_dot), −10,10) [N]
w = S(clip((Fn_meas_previous−.2)/1.8,0,1))
u_normal = (1−w)*u_acq + w*u_contact
Fnom = Fparallel − n*u_normal
delta_ref = 10/38000 m, fixed for all plants
```

这是含几何压深弹簧及速度阻尼的开环目标力注入，Fn测量仅作原接触建立混合，不积分10−Fn。基线没有使用新版query；继承的commit只提供共同因果接触/姿态许可与影子μ记录，β、δc、Fn_hat均不进入历史输出。独立负测试改变这些监测状态后，原平移输出完全不变。

历史执行差异明确：旧实现从已加载的MuJoCo软接触存档标定delta_ref，本轮冷起使用预先固定的名义KV平衡10/38000m，绝不对失配plant重新标定；旧控制通常1kHz，本轮两类均4kHz/250us。路径80mm/10mm/s及d400为共同任务配置。姿态2Hz、原姿态积分、动力学补偿与R2精确posture投影共享；不重建旧正则化姿态泄漏，原历史结果不变。新旧物理历史不可能相同，共同的是初态、plant、噪声和限制。

新版直接复用revised_normal_ds.py，仅在GainDS.query改变切向测得阻力FF系数0/.5/1；.5分支所有query结果逐位等于原R2，另3条50%数据不重跑。法向当前状态模型、beta估计、目标深度/速度限幅及全部门控保持一致。FF实测执行比核对为0、.5、1（浮点误差<5e−16）；Fn_hat、法向命令、beta/mu递推、测力相位及原生slew均已从闭合记录复核。

Plant严格同类显式KV：Fn=max(0,k*delta+40*delta_dot)，仅delta>0；k=26600/38000/49400N/m；Ft=−.15*Fn*tanh(|sT|/.002)*sT/|sT|。底部材料点作用，关闭native tip-table重复接触，其他碰撞/幅值/slew/关节/工作空间保护相同。nominal km38000/cm40不变。R=.080m、圆心[.55,0]m、工具9mm、初始gap7.999161mm、相同q/qvel0、相同原生噪声SHA；.01N/axis、seed3122026。没有人力，不把上一任务扰动混进此矩阵。腕FT惯性补偿采用精确COM加速度，是理想仿真假设。

评分采用当前实际TCP的f0：ell=f0/|f0|，signed speed=ellᵀPv，desired=|f0|；scalar RMSE=RMS(signed−desired)，另外完整保存RMS(||Pv−f0||)。不是沿补偿后的内部速度命令评分。desired因径向修正略高于10mm/s（最大稳态均值10.000024mm/s）。force统一对10N评分，另外报告各自Fref，不将其混同。

固定窗口20–24s：16000原生样本；共同跟踪3.5–24s：82000样本；整时钟0–24s：96000；加载补集0–3.5s：14000。时长=N*250us。共同跟踪窗口全部82000样本均实际加载，没有再按低速、误差或各自Fref筛样。基线Fref=10是配置目标，实际注入为10*w；新版接触后2→10的2s ramp是自己的时钟。

|Plant|模式|Fn均值N|偏差N|Fn RMSE N|signed speed mm/s|speed RMSE mm/s|
|---|---|---:|---:|---:|---:|---:|
|minus30|legacy_open|9.891343299|-0.108656701|0.108656832|6.305060529|3.694941832|
|minus30|new_0|10.000270341|0.000270341|0.000317126|6.264338054|3.735664201|
|minus30|new_50|9.998452134|-0.001547866|0.001675568|8.130634912|1.869375556|
|minus30|new_100|9.993439595|-0.006560405|0.006686409|10.008804388|0.011341625|
|matched|legacy_open|10.000057465|0.000057465|0.000174302|6.264938279|3.735064014|
|matched|new_0|10.000271176|0.000271176|0.000317774|6.264338476|3.735663779|
|matched|new_50|9.998456209|-0.001543791|0.001672488|8.130635615|1.869374854|
|matched|new_100|9.993449213|-0.006550787|0.006677554|10.008809030|0.011345366|
|plus30|legacy_open|10.059591271|0.059591271|0.059591493|6.242981920|3.757020336|
|plus30|new_0|10.000271765|0.000271765|0.000318257|6.264338286|3.735663970|
|plus30|new_50|9.998458664|-0.001541336|0.001670832|8.130635323|1.869375146|
|plus30|new_100|9.993454955|-0.006545045|0.006672350|10.008811873|0.011347594|

匹配plant下原基线法向RMSE0.000174N，低于新版50%的0.001672N；new0仅0.000318N。不能声称新版所有条件力更准。±30%失配下基线本已只有约−.109/+ .060N偏差，新版降到毫牛级；这是局部模型偏置补偿，不是全局刚度识别。100%FF速度略超10mm/s，力残差约−.00655N；100%不是本实验自动选出的新默认。

0%新版与原基线稳态速度基本相同（匹配约6.264mm/s），说明单换法向律并未改善稳态切向跟踪；50%约8.131、100%约10.009mm/s。全0–24s速度RMSE中new0反而比原基线更差，数据如实保留。

|Plant/模式|首物理接触s|完整目标/注入s|整段峰值N @s|0.5s稳定带确认END s|共同3.5–24s力RMSE N|共同速度RMSE mm/s|
|---|---:|---:|---|---:|---:|---:|
|minus30/legacy_open|2.473000|2.503750|11.030576 @ 2.552500|3.072250|0.107979958|3.696939378|
|minus30/new_50|1.037000|3.077250|10.016423 @ 3.035500|3.162750|0.001733695|1.874557761|
|matched/legacy_open|2.473000|2.495250|11.743717 @ 2.533750|3.055250|0.000827524|3.736999446|
|matched/new_50|1.037000|3.077250|10.002977 @ 3.075750|3.176000|0.001728645|1.874557828|
|plus30/legacy_open|2.473000|2.490750|12.280288 @ 2.523250|3.043250|0.060249884|3.758922286|
|plus30/new_50|1.037000|3.077250|10.002629 @ 5.409500|3.183250|0.001724246|1.874557867|

基线晚触桌但目标注入更快；新版早触桌、两秒缓升，峰值较低。不能把不同加载程序的瞬态差别单独归因于beta估计。整0–24s对共同10N目标的力/速度RMSE、对各自Fref的误差，以及加载补集均提供，不只报告末稳态。50%三个plant峰值10.0164/10.0030/10.0026N，原基线11.0306/11.7437/12.2803N。

所有12格无幅值饱和；原基线各6个启动slew限幅间隔，新版各3个，之后没有；没有真实q/v/Fn裁切。之前声明的重力补偿起始力矩仍为slew基线，非从0Nm上电证明。全部硬检查通过仅为有限采样轨迹结论。

测试：新adapter10项、评分3项通过；未重跑旧18项或其他研究套件。首轮adapter的2个失败为测试误把浮点圆心差当成exact-y方向，1.9e−14/3.7e−14N残量；改为按实际f0计算ell，没有改控制律、评分窗或接受容差。原失败日志TEST_FIRST.log保留。闭合数组审阅不是外部独立review；没有联络A/B/D或Original。

主图RSS_STAGE1_TWO_PANEL.png/pdf：左图原开环vs新版50%的稳态真实力均值；右图四模式的signed mean速度。匹配基线接近10N，图不意味着它失败；12格所有RMSE在PLOT_DATA.json/ALL_METRICS.json。n=1/格，不以时间样本制造重复实验或SEM。另有COLD_TRANSIENTS.png和100Hz曲线CSV.gz（只为绘图抽样，统计用完整4kHz）。

运行源commit c23039979e76389b4921b73201e3c4c139244815；实际源码SHA见attempt01/SOURCE.json。父PID 329，start Thu Dec  3 14:54:15 2026，观测OS退出码0，墙钟256.40045070648193s，新增864000原生/216模拟秒，复用288000原生/72模拟秒。无QP/Brake/tank或硬件/耗散认证结论。

实际运行命令（已闭合，不能覆盖原目录）：
```sh
cd /Users/carl/code/contactPassivity/results/worktrees/track-compliance
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.rss_stage1_comparison \
--out /Users/carl/code/contactPassivity/results/worktrees/track-compliance/results/track-compliance/outputs/rss_stage1_comparison_20261203/attempt01
```

未来在本C树以全新目录复现（本轮未执行）：
```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/Users/carl/code/contactPassivity/.venv/bin/python -B -m scripts.reproduce_rss_stage1_comparison \
--out results/track-compliance/outputs/rss_stage1_comparison_reproduction_unique \
--report-dir docs/rss_stage1_comparison_reproduction_unique
```

新输出仍须通过全部原始3条50%参考的source/config/initial/noise/native SHA核对；只改变输出计划路径，不改变任何科学参数。曲线统计复现由analyze_rss_stage1_comparison.py完成，无模型加载。不要直接用旧report目录重跑分析覆盖文件。

新增原始NPZ/元数据分配849575936bytes(约810.2MiB)，超过初始784MiB预测26.2MiB；这是容量预测误差，不是放宽实验/物理阈值。最低768MiB剩余空间保留，未删除任何数据。当前全盘可用约5544017920bytes；其他会话可能并发释放/分配，不能归因给C清理。

测试复现：`PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python -B -m pytest -q tests/test_rss_stage1_comparison.py`（10通过）；相同前缀`-m pytest -q tests/test_rss_stage1_scores.py`（3通过）。均无真实模型构建/原生积分。

原关节映射的等价性：球底相对TCP的r=−.009n，Jc=Jx−[r]×Jrot，因此Jcᵀn=Jxᵀn。共用runner的法向材料点映射与历史法向TCP映射完全等价；切向两者均Jxᵀ。姿态、posture及qfrc_bias各只加一次。
