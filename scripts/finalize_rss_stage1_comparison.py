"""Closed report only; no model construction, simulation, test or new gate."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import numpy as np
from scripts.analyze_rss_stage1_comparison import DOC, ROOT, H, stats, velocity_scores


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(p, obj): Path(p).write_text(json.dumps(obj, indent=2, allow_nan=False)+'\n')


def allocated(root):
    seen = set(); total = 0
    for p in root.rglob('*'):
        if p.is_file() and not p.is_symlink():
            s = p.stat(); key = (s.st_dev, s.st_ino)
            if key not in seen: total += s.st_blocks*512; seen.add(key)
    return total


def main():
    allm = json.loads((DOC/'ALL_METRICS.json').read_text())
    data = json.loads((DOC/'PLOT_DATA.json').read_text())
    plan = json.loads((DOC/'PRE_RUN_PLAN.json').read_text())
    out = ROOT/plan['new_output']; state = json.loads((out/'STATUS.json').read_text())
    source = json.loads((out/'SOURCE.json').read_text())
    assert state['state'] == 'COMPLETE'
    load = []
    for r in allm['cases']:
        path = Path(r['path']); man = json.loads((path/'native/manifest.json').read_text())
        collected = {k: [] for k in ['tick', 'Fn_true', 'task_velocity', 'v_wipe']}
        for ch in man['chunks']:
            with np.load(path/ch['path'], allow_pickle=False) as z:
                mask = z['tick'] < 14000
                for k in collected: collected[k].append(z[k][mask])
                beyond = z['tick'][-1] >= 13999
            if beyond: break
        a = {k: np.concatenate(v) for k, v in collected.items()}; assert len(a['tick']) == 14000
        signed, desired, error, vector, _ = velocity_scores(a['task_velocity'], a['v_wipe'])
        peak = int(np.argmax(a['Fn_true']))
        load.append(dict(id=r['id'], window_s=[0,3.5], native_n=14000,
            force_error_common10_N=stats(a['Fn_true']-10.), signed_speed_mm_s=stats(1000*signed),
            signed_error_mm_s=stats(1000*error), vector_error_mm_s=stats(1000*vector),
            force_peak_N=float(a['Fn_true'][peak]), force_peak_s=float(a['tick'][peak]*H)))
    write(DOC/'LOADING_COMPLEMENT.json', dict(window_definition='[0,3.5) is complement of preregistered [3.5,24) in [0,24); not chosen from curve', cases=load))
    lines = ['已完成12格对照：9条新冷启动、3条逐项核对后复用的50%轨迹。每格仅1条独立轨迹、24s/96000原生间隔；不是16000次独立复现。无中断/物理失败。\n',
        '基线真实来源为c79fc05edc8be3fc33460f60b40d2a59f1346bcd的4个逐字节复制文件，首次几何DS引入e9bed78949e945689fca6618b1a57eebf8b90af2。实际每个原生间隔调用rss_legacy_ds.ds_nominal.nominal_wrench→ds_direct_track.wrench→normal_request，96000次/基线工况；无nominal_ff_config或normal_adaptation_state。原force PI、账本/QP/Brake没有导入执行。\n',
        '历史平移控制律（世界外法向n，P=I−nnᵀ）：\n```text\nf0 = .010*(n×er) − 6*(r−.080)*er [m/s]\nFparallel = 400*(f0−Pv) [N]\nu_contact = 10 + 1000*(delta_ref−delta) − 400*delta_dot [N]\nv_acq = .0015 + .0025*tanh((max(−delta,0)/.002)^2) [m/s]\nu_acq = clip(400*(v_acq−delta_dot), −10,10) [N]\nw = S(clip((Fn_meas_previous−.2)/1.8,0,1))\nu_normal = (1−w)*u_acq + w*u_contact\nFnom = Fparallel − n*u_normal\ndelta_ref = 10/38000 m, fixed for all plants\n```\n',
        '这是含几何压深弹簧及速度阻尼的开环目标力注入，Fn测量仅作原接触建立混合，不积分10−Fn。基线没有使用新版query；继承的commit只提供共同因果接触/姿态许可与影子μ记录，β、δc、Fn_hat均不进入历史输出。独立负测试改变这些监测状态后，原平移输出完全不变。\n',
        '历史执行差异明确：旧实现从已加载的MuJoCo软接触存档标定delta_ref，本轮冷起使用预先固定的名义KV平衡10/38000m，绝不对失配plant重新标定；旧控制通常1kHz，本轮两类均4kHz/250us。路径80mm/10mm/s及d400为共同任务配置。姿态2Hz、原姿态积分、动力学补偿与R2精确posture投影共享；不重建旧正则化姿态泄漏，原历史结果不变。新旧物理历史不可能相同，共同的是初态、plant、噪声和限制。\n',
        '新版直接复用revised_normal_ds.py，仅在GainDS.query改变切向测得阻力FF系数0/.5/1；.5分支所有query结果逐位等于原R2，另3条50%数据不重跑。法向当前状态模型、beta估计、目标深度/速度限幅及全部门控保持一致。FF实测执行比核对为0、.5、1（浮点误差<5e−16）；Fn_hat、法向命令、beta/mu递推、测力相位及原生slew均已从闭合记录复核。\n',
        'Plant严格同类显式KV：Fn=max(0,k*delta+40*delta_dot)，仅delta>0；k=26600/38000/49400N/m；Ft=−.15*Fn*tanh(|sT|/.002)*sT/|sT|。底部材料点作用，关闭native tip-table重复接触，其他碰撞/幅值/slew/关节/工作空间保护相同。nominal km38000/cm40不变。R=.080m、圆心[.55,0]m、工具9mm、初始gap7.999161mm、相同q/qvel0、相同原生噪声SHA；.01N/axis、seed3122026。没有人力，不把上一任务扰动混进此矩阵。腕FT惯性补偿采用精确COM加速度，是理想仿真假设。\n',
        '评分采用当前实际TCP的f0：ell=f0/|f0|，signed speed=ellᵀPv，desired=|f0|；scalar RMSE=RMS(signed−desired)，另外完整保存RMS(||Pv−f0||)。不是沿补偿后的内部速度命令评分。desired因径向修正略高于10mm/s（最大稳态均值10.000024mm/s）。force统一对10N评分，另外报告各自Fref，不将其混同。\n',
        '固定窗口20–24s：16000原生样本；共同跟踪3.5–24s：82000样本；整时钟0–24s：96000；加载补集0–3.5s：14000。时长=N*250us。共同跟踪窗口全部82000样本均实际加载，没有再按低速、误差或各自Fref筛样。基线Fref=10是配置目标，实际注入为10*w；新版接触后2→10的2s ramp是自己的时钟。\n',
        '|Plant|模式|Fn均值N|偏差N|Fn RMSE N|signed speed mm/s|speed RMSE mm/s|\n|---|---|---:|---:|---:|---:|---:|']
    for r in data['rows']:
        lines.append('|{}|{}|{:.9f}|{:.9f}|{:.9f}|{:.9f}|{:.9f}|'.format(r['plant'],r['mode'],r['Fn_mean_N'],r['Fn_bias_N'],r['Fn_RMSE_N'],r['speed_mean_mm_s'],r['speed_RMSE_mm_s']))
    lines += ['\n匹配plant下原基线法向RMSE0.000174N，低于新版50%的0.001672N；new0仅0.000318N。不能声称新版所有条件力更准。±30%失配下基线本已只有约−.109/+ .060N偏差，新版降到毫牛级；这是局部模型偏置补偿，不是全局刚度识别。100%FF速度略超10mm/s，力残差约−.00655N；100%不是本实验自动选出的新默认。\n',
        '0%新版与原基线稳态速度基本相同（匹配约6.264mm/s），说明单换法向律并未改善稳态切向跟踪；50%约8.131、100%约10.009mm/s。全0–24s速度RMSE中new0反而比原基线更差，数据如实保留。\n',
        '|Plant/模式|首物理接触s|完整目标/注入s|整段峰值N @s|0.5s稳定带确认END s|共同3.5–24s力RMSE N|共同速度RMSE mm/s|\n|---|---:|---:|---|---:|---:|---:|']
    for r in allm['cases']:
        if r['mode'] not in ['legacy_open','new_50']: continue
        w=r['windows']['common_tracking'];hold=r['first_common10_band_hold']
        lines.append('|{}/{}|{:.6f}|{:.6f}|{:.6f} @ {:.6f}|{}|{:.9f}|{:.9f}|'.format(r['plant'],r['mode'],r['first_physical_contact_s'],r['first_full_target_or_injection_s'],r['force_peak_N'],r['force_peak_s'],'null' if hold is None else f"{hold['confirmation_END_s']:.6f}",w['force_error_common10_N']['RMSE'],w['signed_speed_error_mm_s']['RMSE']))
    lines += ['\n基线晚触桌但目标注入更快；新版早触桌、两秒缓升，峰值较低。不能把不同加载程序的瞬态差别单独归因于beta估计。整0–24s对共同10N目标的力/速度RMSE、对各自Fref的误差，以及加载补集均提供，不只报告末稳态。50%三个plant峰值10.0164/10.0030/10.0026N，原基线11.0306/11.7437/12.2803N。\n',
        '所有12格无幅值饱和；原基线各6个启动slew限幅间隔，新版各3个，之后没有；没有真实q/v/Fn裁切。之前声明的重力补偿起始力矩仍为slew基线，非从0Nm上电证明。全部硬检查通过仅为有限采样轨迹结论。\n',
        '测试：新adapter10项、评分3项通过；未重跑旧18项或其他研究套件。首轮adapter的2个失败为测试误把浮点圆心差当成exact-y方向，1.9e−14/3.7e−14N残量；改为按实际f0计算ell，没有改控制律、评分窗或接受容差。原失败日志TEST_FIRST.log保留。闭合数组审阅不是外部独立review；没有联络A/B/D或Original。\n',
        '主图RSS_STAGE1_TWO_PANEL.png/pdf：左图原开环vs新版50%的稳态真实力均值；右图四模式的signed mean速度。匹配基线接近10N，图不意味着它失败；12格所有RMSE在PLOT_DATA.json/ALL_METRICS.json。n=1/格，不以时间样本制造重复实验或SEM。另有COLD_TRANSIENTS.png和100Hz曲线CSV.gz（只为绘图抽样，统计用完整4kHz）。\n',
        '运行源commit '+source['source_commit']+'；实际源码SHA见attempt01/SOURCE.json。父PID '+str(source['pid'])+'，start '+source['pid_start']+'，观测OS退出码0，墙钟'+str(state['elapsed_wall_s'])+'s，新增864000原生/216模拟秒，复用288000原生/72模拟秒。无QP/Brake/tank或硬件/耗散认证结论。\n',
        '实际运行命令（已闭合，不能覆盖原目录）：\n```sh\ncd '+str(ROOT)+'\nPYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \\\n/Users/carl/code/contactPassivity/.venv/bin/python -B -m kuka_table_sim.rss_stage1_comparison \\\n--out '+str(out)+'\n```\n',
        '未来在本C树以全新目录复现（本轮未执行）：\n```sh\nPYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \\\n/Users/carl/code/contactPassivity/.venv/bin/python -B -m scripts.reproduce_rss_stage1_comparison \\\n--out results/track-compliance/outputs/rss_stage1_comparison_reproduction_unique \\\n--report-dir docs/rss_stage1_comparison_reproduction_unique\n```\n',
        '新输出仍须通过全部原始3条50%参考的source/config/initial/noise/native SHA核对；只改变输出计划路径，不改变任何科学参数。曲线统计复现由analyze_rss_stage1_comparison.py完成，无模型加载。不要直接用旧report目录重跑分析覆盖文件。\n']
    (DOC/'REPORT.md').write_text('\n'.join(lines))
    files = [p for p in DOC.iterdir() if p.is_file() and p.name not in ['FINAL_MANIFEST.json','PROCESS_CLOSURE.json']]
    write(DOC/'PROCESS_CLOSURE.json', dict(status='COMPLETE', actual_source_commit=source['source_commit'],
        config_sha256=sha(ROOT/plan['configuration_path']), pid=source['pid'], pid_start=source['pid_start'],
        observed_OS_exit_code=0, wall_s=state['elapsed_wall_s'], new_cold_trajectories=9,
        reused_trajectories=3, actual_new_native=864000, evaluated_native_including_reuse=1152000,
        independent_repeats_per_cell=1, all_cells_complete=True, failures=[],
        first_test_failures_retained=str(DOC/'TEST_FIRST.log'),
        original_files_preserved=True, no_QP_Brake_tanks=True,
        new_raw_allocated_bytes=allocated(out), new_docs_allocated_bytes=allocated(DOC),
        free_bytes_now=shutil.disk_usage(ROOT).free,
        global_free_delta='Other sessions may allocate/free concurrently; not attributed to C. No cleanup performed.',
        checkpoints='finite independent nominal DS comparison; external review pending user; no checkpoint release'))
    print(json.dumps({'rows':len(data['rows']),'raw_allocated_bytes':allocated(out),'free_bytes':shutil.disk_usage(ROOT).free,'report':str(DOC/'REPORT.md')}))


if __name__ == '__main__': main()
