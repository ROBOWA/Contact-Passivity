# A09ce continuous three pushes: C soft material-point field ON/OFF

实际三轮均已施加并释放。OFF 最终 Track；ON 中推后恢复一次，第三推后停在 Yield，第二次恢复候选未获准。此视频展示真实有限结果，不是稳定边擦边让的成功演示。

## Fixed source and binding

- C session `01a1f63b-981f-7361-b0d2-6662ddf847fa`, project research, cwd `/Users/carl/code/contactPassivity/results/worktrees/track-compliance`, branch `track/compliance`。request `track-c-a-three-push-paired-video-20261120-01`; receipt `8d158dc1-a21c-47ac-a064-a91351466539`; turn `01a1f7fd-ac61-7421-84f9-402819c92d25`。
- A binding `01a1f63b-967d-7800-b439-1852674ef8e5`, research, `track-failure` worktree/branch, read only。冻结时 A HEAD `09ce00a528a7f326b489e076f538d1dd352319ed`；确切场景为 A `results/track-failure/outputs/stage11_three_pushes_updated_09ce00a/{run_scenario.py,scenario.json,run/}`，当时仍在运行。完成后的原始 OFF 27 个文件按字节冻结复用，见 `OFF_REUSE.json`，不是另跑或重标旧 Stage10/11 视频。
- C 起点 `96b194b383f41f57c69d4890f9d18feec32a8c90`；准备 commit `fe51ba2aaf7789048033018b612ae07d49aeca9a`；实际 ON wrapper `095f7e8035be64eb25840165d5e5c8385f827a2b`。隔离树以 A09ce 加入 C `ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3` 相对 `7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96` 的 field delta；159 文件含158控制模块由 `EXECUTION_SOURCE_v2.json` 绑定，具体差异 [A09ce00a_Cfield.patch](A09ce00a_Cfield.patch)。主 C runtime 未覆盖，A/其他轨未修改。报告最终 HEAD 见输出 `COMMIT.json`。

**运行期间 A 已推进：** 准备冻结为03:12:17 EST，ON_v2于03:32:23启动；A 于04:39:57提交 `e435384d740395e9ca256a33872ae20e25ca9b33`，修复 Recover 后 contact governor 的时钟/历史保留，并另启不同配方的 advisor demo。本次保持固定源，没有中途替换。第三推的旧 Recover 接触丢失路径受到这个差异影响，不能把本结果当成 e435384 新版结论。精确 diff/时间见 `A_LATER_SOURCE.json`、`A_LATER_RECOVERY_CHANGE.patch`。

## Protocol and objective

同一个23.180s原始物理/控制器历史/上次扭矩入口，E_c=4J、E_min=1J、H=8mJ。10N法向任务、20cm直径圆；link4局部材料点 `(0.0035663333701911916,0.036660331846798816,0.11215833317286493)m`。保留绝对XY锚点/原输入历史，三轮 Kxy/Dxy 为4/.5、200/3、120/15，ramp/hold/release分别 .1/.4/.1、.2/.4/.2、.25/.8/.25s；A新版fixture平面化，实际fHz全部0。Kz=Dz=0来自输入配方，C目标/速度误差仍为完整XYZ材料点量，未用TCP替代或投影该代价。

保持A contact fixes/native upper advisory、affine15N、TCP .2m/s门限、无正Track力下限、gravity_settled、native任务耗散返还/运行中存入、原支付/恢复/8mJ起始门控。ON仅显式使用C默认 Level2软代价：w=1000、gain=.01m/s/N、.1–1N smootherstep激活、tanh目标速度上限.04m/s；inactive移除整个代价。主Level1/预算/硬行/银行规则未改。新模块只消费当前world human-ON-robot力及点契约；外部预测/仿真仍使用已知弹簧手模型，不能称全控制器model-free或FT-only。

两个选定历史确定性、无随机种子。全局初始相同，之后同一手模型不代表同一实际力。第三轮ON的起点姿态与OFF已不同，锚点相同但实际力方向也不同。OFF/ON实际起点分别53.181/53.181、57.181/57.181、61.181/61.972s，全部起点H=8mJ、原门控通过，没有轮间重置。

## Actual measurements

完整输入窗口为各自 `[time_s,end_s)`；force-active定义 `||fH||>1e-6N`，field-active另按>.1N。顺力travel为原生左端点速度沿每个实际瞬时力方向的积分。固定轴来自共同的冻结锚点位移，若为零用原始平面offset；不是各自变化后的offset。每原生.25ms用当前实际力计算诊断target，OFF同定义；控制器目标则在每个1ms求解前固定。

|Arm/轮|实际力峰 N / active s|完整窗口顺力 travel mm|固定轴位移 mm|target RMS mm/s|后续状态|
|---|---:|---:|---:|---:|---|
|OFF/weak|0.042313 / 0.59700|-5.757952|-5.780509|10.795525|一直Track|
|OFF/medium|3.499204 / 0.79875|+1.375249|+8.280258|23.090203|一直Track|
|OFF/strong|1.566751 / 1.29800|-4.276233|-4.277944|15.309061|一直Track|
|ON/weak|0.042313 / 0.59700|-5.757952|-5.780509|10.795525|一直Track|
|ON/medium|2.430699 / 0.79825|+12.963806|-0.096505|26.156472|Track返回61.781s|
|ON/strong|1.875950 / 1.29800|+10.300038|-10.321239|6.734324|未返回Track；最后Yield|

共同Track使用各自推力起点对齐，止于任一侧第一次离开Track（不是强行同绝对时钟）；下表用双方force-active交集，独立各侧active及完整Track掩码另见 `COMMON_TRACK.csv`。

|轮 / Track窗口 s|active交集 s|顺力travel OFF→ON mm|target RMS OFF→ON mm/s|
|---|---:|---:|---:|
|weak / [0,0.600)|0.59700|-5.757952 → -5.757952|10.795525 → 10.795525|
|medium / [0,0.099)|0.09825|-0.117228 → +0.299037|10.560111 → 5.095762|
|strong / [0,0.408)|0.40675|-2.771828 → +5.525106|16.522959 → 5.137199|

弱推峰值.042313N低于死区，ON/OFF完全相同。中推Track内改善仅.416265mm；完整+12.963806mm中，Track+.299037、supervisory Brake+12.564581、Yield+.100189mm，约97.7%发生在离开Track后，不能直接计为新field求解的效果。强推Track内有可测的约5.53mm顺力运动；同时任务TCP抬起、接触丢失，且输入方向受前次恢复历史影响。 强推绝对锚点相同，但起点XY offset从OFF(−8.754,+1.555)mm变为ON(+20.249,−3.369)mm，实际力方向反向；正向travel的改观不能全部视为该轮field新增响应。

共同Track的最大绝对TCP间距，中推.223936mm、强推45.590146mm；强推的大间距包含入场前的姿态/相位差，不是该轮独立增量。强推两侧各自起点扣除后的TCP位移差约16.7mm，主要是ON上抬；端点参考相位差−.406941rad。部分缓存名义段没有reference_x，逐参考RMS对应项保持null；没有填0。

|Arm/轮|Fn均值 / 峰值含后窗 N|交互Fn<5N秒|完整轮Eavail min J / H min mJ|
|---|---:|---:|---:|
|OFF/weak|10.009343 / 10.015723|0.00000|2.931262 / 7.832637|
|OFF/medium|9.686767 / 10.483027|0.00000|2.937353 / 6.519461|
|OFF/strong|3.133475 / 10.001983|0.92350|2.930051 / 4.397572|
|ON/weak|10.009343 / 10.015723|0.00000|2.931262 / 7.832637|
|ON/medium|1.655607 / 16.680154|0.68625|2.850687 / 7.993352|
|ON/strong|0.876067 / 12.950530|1.18700|2.897995 / 8.000000|

OFF全程supervisory Track，但第三推有SEARCH/实际零桌面接触，不是全程稳定10N擦拭。ON中推Fn>15共27.75ms，其中25.75ms已在Track；最大16.680154N@57.280750s为supervisory Brake中的保存Delay首毫秒。A的native上力限为advisory，prefix_verified不证明实际Fn≤15N。

## First rejection, recovery, and endpoint

- 中推：首个实际root57.280s新候选 `hard_affine_infeasible`，HiGHS Level1 status2；不猜测未求证的最小冲突行集。执行保存后备：Brake57.280→Yield57.921→Recover58.381→实际Track61.781；第三轮等原有完整恢复计划结束后于61.972安装。
- 强推：root62.380s拒绝的候选在假想node62.388s报告 `recovery contact lost; supervisor response required`（冻结的 `execution_v2/kuka_table_sim/recover_reference.py:314`）；该候选node未执行。实际Brake62.380→Yield62.621。C field配置跨真实Recover保持：第三轮362个实际active QP，加中推68，共430个均通过源样本/配置/实际表示扭矩目标复算。旧A Recover丢失governor的已知差异见上节，不能单独归因给field公式。
- 第三次释放63.272s后实际观察.308s，至63.580s Yield停止。原verified_capture三条隔离候选在既有6s connector horizon内均没有measured Track handoff；首条预测末端69.580s仍NormalApproach、Fn0、TCP z=.1596165m。全部是假想候选，没有执行或计入实际工作，也没有延长窗口/修改门限。
- 实际OFF40.811s/163244native rows，final Track/H8mJ/first_failure null；ON40.400s/161600rows，final Yield/H8mJ，`first_failure=recovery_prepare/recovery_candidate_search_exhausted`。两者prefix_verified=true；原engine的full-mission passed=false分别保留，OFF部分旧强制Brake/terminal展示条件未满足，ON还存在真实恢复失败。

实际signed/positive outgoing human work OFF −4.799255/+5.280971mJ，ON −38.582303/+.174011mJ；支付E→H为5.250330/.167363mJ，实际任务credit为1.288225/1.149408J，c_R=0。不能把Brake/Yield的银行改善全部归给field。独立全局E/H closure≤4.22e−14J/1.0e−16J，human power恒等式误差0；所有实际银行floor保留。

## Video, validation and reproduction

`videos/C_A_three_pushes_ON_OFF.mp4`：865帧/28.833333s、1280×720/30fps、H264 High/yuv420p/faststart、6547912bytes；SHA256 `3c37c7299c12c8ace4b0f103f923afb6ff2603673aa6a1c4d1a06755746f39ab`。同一固定45°相机、真实q/材料点/力，运动scale1；箭头实际world人对机器人力，.05m/N且cap.12m。三段interaction0.25x，后续等待/恢复分别压缩、明确每侧clock/rate，末端暂停均标记。首个30s无交互圈省略并标注。未动画任何拒绝候选或69.58s恢复预测。

完整解码865帧，1730个画面原生行引用逐值核对，材料点FK最大误差0；峰值frame283@9.433333video秒对应实际57.280750s/16.680154N。另抽取每轮force peak附近的成片帧79/287/293/574/653并视检。pre-active34.032s/136128rows所有物理/命令/账本/相位逐位等于A；60项staged field/A credit/contact-policy测试通过，v2全部158控制模块与v1相同；额外writer字节等价4例。真实active目标430条全部按represented torque−nominal复算，原生旧检查/保护未改。

失败/部分尝试均保留：首次preparation冲突退出码处理修正；v1 `runs/ON`在force开始前因主机GC性能中止（INT后TERM，exit−15），不拼接到最终ON。v2只改变host GC/日志写出；选定 `runs/ON_v2` 从原入口全程连续。两A/C旧runner均在结果保存后最后console打印遇ndarray TypeError；C复现并仅修复adapter最后打印，前序AST完全一致，`host_fix/`保存修复与检查，原冻结000adc…runner及结果不改、物理不重跑。分析首轮直接脚本import失败日志也保留，随后用模块方式全部通过。

输出根为 C `results/track-compliance/outputs/force_field_v1/three_pushes_A09ce00a/`。主要证据：`runs/{OFF,ON_v2}/run/{physical_log.npz,ticks.json,inputs.json,rounds.json,attempts.json,summary.json}`；METRICS/TABLE/COMMON_TRACK、PRE_ACTIVE_PARITY、VALIDATION、EXECUTION_SOURCE_v2、OFF_REUSE、A_LATER_SOURCE、videos/{VIDEO,RAW_READBACK}、COMMIT/MANIFEST。每份源/输入/配置/原生/视频hash见清单，所有旧C输出保持原bytes。日志 C `results/track-compliance/logs/three_push_*.log`。

只重读已有证据（cwd C，现有venv，无新实验）：
```sh
PYTHONDONTWRITEBYTECODE=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m scripts.audit_c_three_push
PYTHONDONTWRITEBYTECODE=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m scripts.verify_c_three_push
PYTHONDONTWRITEBYTECODE=1 /Users/carl/code/contactPassivity/.venv/bin/python -B -m scripts.audit_c_three_push_video
```

实际闭环命令/初始源/种子及环境在 ON_v2_INVOCATION、scenario/config/source manifests；精确旧wrapper commit095f7e8。最终render脚本拒绝覆盖已有MP4；审核无需再跑物理。主机录制性能很慢（ON4092s wall），这是离线同模型证据，不从受竞争的整程wall时间推断field开销或实时能力。无DS/estimator/paid-Recover redesign、参数扫、物理保护/预算改变、其他轨修改、硬件或push。
