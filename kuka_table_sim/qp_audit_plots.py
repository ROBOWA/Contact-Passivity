"""Saved-data scientific figures for QP audit checkpoint2; never simulates.

Actual executed fallback and discarded future branches deliberately retain
separate curves.  No frame/state interpolation across a branch switch occurs.
All input hashes and the exact plotting command are recorded beside new PNGs.
Run only after timing jobs finish to keep their wall measurements uncontended.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import shlex
import sys

import numpy as np


DEFAULT=Path('results/kuka_compute_audit_20261119/checkpoint2')
CASE_ORDER=('same_world_tool_tcp_plusY_2N','same_world_intermediate_plusY_2N','actual_tangent_plus_2N')
CASE_LABELS=('Tool point +Y,2N','Middle link3 +Y,2N','Link5 fixed +T,2N')
COLORS=dict(actual='#20262E',forecast='#B43F77',center='#3268B0',raw='#E69F00',
            nominal='#7351A0',prefix='#D07B25',brake='#287BAA',threshold='#BA3030')


def read_json(path):return json.loads(Path(path).read_text())
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def arrays(path,keys):
    with np.load(path,allow_pickle=False) as z:return {k:z[k].copy() for k in keys}
def finite(values):return np.asarray([np.nan if v is None else float(v) for v in values])
def _clean_axes(ax):
    ax.grid(True,color='#D8DEE5',alpha=.65,linewidth=.6)
    ax.spines[['top','right']].set_visible(False)
def _save(fig,path):
    fig.savefig(path,dpi=185,facecolor='white',bbox_inches='tight')
    import matplotlib.pyplot as plt
    plt.close(fig)


def plot_conflicts(checkpoint,out,inputs):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    root=checkpoint/'branch_audit/first_replay_v5'
    first_index=read_json(checkpoint.parent/'checkpoint1/checkpoint.json')['historical_FIRST']
    raw_paths={x['case_id']:Path(x['raw_run']) for x in first_index}
    inputs.add(checkpoint.parent/'checkpoint1/checkpoint.json')
    fig,axes=plt.subplots(3,2,figsize=(12.4,9.3),constrained_layout=True)
    data=[]
    for row,(cid,title) in enumerate(zip(CASE_ORDER,CASE_LABELS)):
        case=root/cid;analysis=read_json(case/'analysis.json');history=read_json(case/'predecessor_history.json')
        inputs.update((case/'analysis.json',case/'predecessor_history.json',case/'prefixes.npz'))
        source=raw_paths[cid]/'physical_log.npz';inputs.add(source)
        actual=arrays(source,('t','qvel','tau_a'))
        replay=arrays(case/'prefixes.npz',('native_center__t_end','native_center__v','native_center__tau_a',
            'approx_center__t_end','approx_center__v'))
        t0=analysis['root_admission_s'];failed=analysis['candidate_native_time_s']
        lo=max(float(actual['t'][0]),t0-.030);hi=failed+.0015
        select=(actual['t']>=lo-1e-10)&(actual['t']<=hi+1e-10)
        future=history['discarded_future'];ft=np.asarray([x['time_s'] for x in future]);fx=(ft-t0)*1000
        actual_x=(actual['t'][select]-t0)*1000
        native_x=(replay['native_center__t_end']-t0)*1000
        approx_x=(replay['approx_center__t_end']-t0)*1000
        ax=axes[row,0]
        ax.plot(actual_x,actual['qvel'][select,6],color=COLORS['actual'],lw=2.,label='ACTUAL executed branch (cached fallback after0)')
        ax.plot(fx,[x['qdot7'] for x in future],color=COLORS['forecast'],ls='--',marker='o',ms=3,lw=1.8,
                label='UNCOMMITTED forecast states')
        ax.plot(native_x,replay['native_center__v'][:,6],color=COLORS['center'],marker='s',ms=3,lw=1.5,
                label='Native replay of rejected nominal')
        ax.plot(approx_x,replay['approx_center__v'][:,6],color=COLORS['nominal'],ls=':',lw=1.8,
                label='Approximate predictor, same saved state/input')
        ax.axhline(-2,color=COLORS['threshold'],ls='--',lw=1.1,label='Retained joint lower speed −2rad/s')
        ax.axvline(0,color='#67717E',ls=':',lw=1.1)
        ax.axvline((failed-t0)*1000,color=COLORS['forecast'],ls=':',lw=1.)
        ax.set_title(f'{title}: actual vs discarded future',loc='left',fontweight='bold')
        ax.set_ylabel('Joint7 velocity [rad/s]')
        ax.text(.015,.035,f'Actual Brake dispatch {t0:.3f}s; failed future {failed:.3f}s',
                transform=ax.transAxes,fontsize=8,color='#495463',bbox=dict(facecolor='white',edgecolor='none',alpha=.92,pad=1.5))
        ax=axes[row,1]
        ax.step(actual_x,actual['tau_a'][select,6],where='post',color=COLORS['actual'],lw=2.,label='ACTUAL applied torque')
        ax.plot(fx,finite([x['raw_requested_tau7'] for x in future]),color=COLORS['raw'],ls='--',marker='.',
                label='UNCOMMITTED raw requested torque')
        ax.plot(fx,finite([x.get('nominal_tau7') for x in future]),color=COLORS['nominal'],ls='--',marker='.',
                label='UNCOMMITTED nominal after amp/slew')
        ax.plot(fx,finite([x.get('applied_tau7') for x in future]),color=COLORS['forecast'],marker='o',ms=3,lw=1.8,
                label='UNCOMMITTED forecast QP torque')
        prev=analysis['candidate_previous_actual_tau_Nm'][6];when=(failed-t0)*1000
        ax.add_patch(Rectangle((when,prev-.15),1.,.3,facecolor=COLORS['center'],edgecolor=COLORS['center'],alpha=.12,
                              label='Allowed slew interval at failed state'))
        ax.plot([when],[analysis['candidate_nominal_torque_Nm'][6]],'x',color=COLORS['threshold'],ms=6,mew=1.5)
        ax.axvline(0,color='#67717E',ls=':',lw=1.1)
        ax.set_title('Joint7 command history and slew-limited nominal',loc='left',fontweight='bold')
        ax.set_ylabel('Joint7 torque [N·m]')
        ax.text(.015,.035,'Magnitude ±40N·m; slew ±0.15N·m/1ms. No feasible final QP torque.',
                transform=ax.transAxes,fontsize=8,color='#495463',bbox=dict(facecolor='white',edgecolor='none',alpha=.92,pad=1.5))
        for ax in axes[row]:
            ax.set_xlim((lo-t0)*1000,(hi-t0)*1000);_clean_axes(ax)
            if row==2:ax.set_xlabel('Time since ACTUAL rejection / Brake dispatch [ms]')
        if row==0:
            axes[row,0].legend(loc='upper left',fontsize=7.2,framealpha=.92)
            axes[row,1].legend(loc='upper left',fontsize=7.2,framealpha=.92)
        data.append(dict(case_id=cid,actual_dispatch_s=t0,failed_future_s=failed,
            native_center_qdot7_rad_s=replay['native_center__v'][:,6].tolist(),
            approximate_center_qdot7_rad_s=replay['approx_center__v'][:,6].tolist(),
            source_scope='Separate ACTUAL fallback and UNCOMMITTED queue; same numeric time is not same state or branch.'))
    fig.suptitle('Historical hard-row conflicts: branch-consistent evidence\nRejected queue predictions were never applied to the robot simulation',fontsize=13,fontweight='bold')
    path=out/'historical_joint7_branches.png';_save(fig,path)
    return path,data


def plot_speed_rejection(checkpoint,out,inputs):
    import matplotlib.pyplot as plt
    root=checkpoint/'branch_audit/frozen_speed2x_replay'
    rejected=root/'rejected_branches/046';meta=read_json(rejected/'rejected.json');inputs.add(rejected/'rejected.json')
    native_file=root/'run/physical_log.npz';inputs.update((native_file,rejected/'rejected.npz'))
    a=arrays(native_file,('t','t_end','verified_tool_velocity','task_force','tau_a','b_E','B_H'))
    keys=['prefix_requested','cert_commands','terminal_requested_commands','terminal_commands']
    for prefix in ('prefix','terminal'):
        keys.extend(prefix+'__'+name for name in ('t','t_end','tool_v','Fn','tau_a','balances','phase'))
    r=arrays(rejected/'rejected.npz',keys)
    t0=meta['initial_time_s'];end=float(r['terminal__t_end'][-1]);lo=t0-.005;hi=end+.003
    sel=(a['t']>=lo-1e-10)&(a['t_end']<=hi+1e-10)
    actual_x=(a['t'][sel]-t0)*1000;actual_end_x=(a['t_end'][sel]-t0)*1000
    px=(r['prefix__t']-t0)*1000;pe=(r['prefix__t_end']-t0)*1000
    bx=(r['terminal__t']-t0)*1000;be=(r['terminal__t_end']-t0)*1000
    actual_speed=np.linalg.norm(a['verified_tool_velocity'][sel],axis=1)
    pspeed=np.linalg.norm(r['prefix__tool_v'],axis=1);bspeed=np.linalg.norm(r['terminal__tool_v'],axis=1)
    cross=np.flatnonzero(bspeed>.2+1e-7)
    if not len(cross):raise ValueError('Saved rejected branch does not cross declared speed criterion')
    first=int(cross[0]);first_time=float(r['terminal__t_end'][first]);first_speed=float(bspeed[first])
    delay=(r['terminal__phase']=='Delay');brake_start=float(r['terminal__t'][np.flatnonzero(~delay)[0]])
    fig,axes=plt.subplots(3,2,figsize=(12.4,9.1),sharex=True,constrained_layout=True)
    ax=axes[0,0]
    ax.plot(actual_end_x,actual_speed,color=COLORS['actual'],lw=2.,label='ACTUAL cached fallback')
    ax.plot(pe,pspeed,color=COLORS['prefix'],ls='--',lw=1.8,label='UNCOMMITTED Track prefix')
    ax.plot(be,bspeed,color=COLORS['brake'],ls='--',lw=1.8,label='UNCOMMITTED Delay / Brake')
    ax.axhline(.2,color=COLORS['threshold'],ls=':',lw=1.2,label='Historical supplemental0.2m/s')
    ax.plot((first_time-t0)*1000,first_speed,'x',color=COLORS['threshold'],ms=7,mew=1.5)
    ax.annotate(f'First gate crossing\n{first_time:.4f}s, {first_speed:.6f}m/s',
        xy=((first_time-t0)*1000,first_speed),xytext=(.03,.60),textcoords='axes fraction',fontsize=8,
        arrowprops=dict(arrowstyle='->',color=COLORS['threshold']),color=COLORS['threshold'])
    ax.set_ylabel('WORLD TCP speed [m/s]');ax.set_title('Speed: actual and rejected successor are separate',loc='left',fontweight='bold')
    ax.legend(loc='upper left',fontsize=7.5,framealpha=.92)
    ax=axes[0,1]
    ax.plot(actual_x,a['task_force'][sel,2],color=COLORS['actual'],lw=2.,label='ACTUAL native normal force')
    ax.plot(px,r['prefix__Fn'],color=COLORS['prefix'],ls='--',label='UNCOMMITTED Track')
    ax.plot(bx,r['terminal__Fn'],color=COLORS['brake'],ls='--',label='UNCOMMITTED Brake')
    ax.axhline(10,color='#7D8793',ls=':',lw=1,label='Track objective10N')
    ax.axhline(15,color=COLORS['threshold'],ls=':',lw=1,label='Retained upper bound15N')
    ax.axhline(0,color='#7D8793',lw=.7);ax.set_ylabel('Normal force [N]')
    ax.set_title('Predicted contact unloading during Brake',loc='left',fontweight='bold');ax.legend(fontsize=7.3,loc='upper right')
    for column,joint in enumerate((0,2)):
        ax=axes[1,column]
        ax.step(actual_x,a['tau_a'][sel,joint],where='post',color=COLORS['actual'],lw=2.,label='ACTUAL applied')
        tx=(r['prefix__t'][::4]-t0)*1000
        ax.step(tx,r['prefix_requested'][:,joint],where='post',color=COLORS['prefix'],ls=':',label='Forecast Track requested')
        ax.step(tx,r['cert_commands'][:,joint],where='post',color=COLORS['prefix'],ls='--',label='Forecast Track realized')
        tx=(r['terminal__t'][::4]-t0)*1000
        ax.step(tx,r['terminal_requested_commands'][:,joint],where='post',color=COLORS['brake'],ls=':',label='Forecast Delay/Brake requested')
        ax.step(tx,r['terminal_commands'][:,joint],where='post',color=COLORS['brake'],ls='--',label='Forecast Delay/Brake realized')
        ax.set_ylabel(f'Joint{joint+1} torque [N·m]');ax.set_title('Requested reversal vs actual slew realization',loc='left',fontweight='bold')
        ax.legend(fontsize=7.,loc='best',ncol=1)
    for column,(label,values,column_i,factor) in enumerate((('Available controller bank [J]',a['b_E'],0,1.),('Human bank [mJ]',a['B_H'],1,1000.))):
        ax=axes[2,column]
        ax.plot(actual_end_x,values[sel]*factor,color=COLORS['actual'],lw=2.,label='ACTUAL settled bank')
        ax.plot(pe,r['prefix__balances'][:,column_i]*factor,color=COLORS['prefix'],ls='--',label='UNCOMMITTED Track')
        ax.plot(be,r['terminal__balances'][:,column_i]*factor,color=COLORS['brake'],ls='--',label='UNCOMMITTED Delay/Brake')
        ax.set_ylabel(label);ax.set_xlabel('Time since ACTUAL rejection / fallback dispatch [ms]')
        ax.set_title('Paired accounting, separate branch trajectories',loc='left',fontweight='bold')
        ax.legend(fontsize=7.5,loc='best')
    for ax in axes.flat:
        ax.axvline(0,color='#67717E',ls=':',lw=1.)
        ax.axvline((brake_start-t0)*1000,color=COLORS['brake'],ls=':',lw=.8)
        ax.set_xlim((lo-t0)*1000,(hi-t0)*1000);_clean_axes(ax)
    fig.suptitle('Frozen historical2× replay: rejected successor046\nHypothetical Track→held command→fixed damping Brake; no rejected sample was executed',fontsize=13,fontweight='bold')
    path=out/'historical_2x_rejected_successor.png';_save(fig,path)
    return path,dict(actual_dispatch_s=t0,predicted_brake_start_s=brake_start,
        first_speed_crossing_s=first_time,first_speed_crossing_m_s=first_speed,
        rejected_trace_speed_peak_m_s=float(bspeed.max()),
        actual_speed_peak_in_plotted_window_m_s=float(actual_speed.max()),
        predicted_contact_force_min_N=float(r['terminal__Fn'].min()),
        scope='Rejected trace ends after the first failing resolved1ms step; peak is not a completed Brake trajectory peak.')


def plot_runtime(checkpoint,out,inputs,timing_paths):
    import matplotlib.pyplot as plt
    valid=[];seen=set()
    for path in timing_paths:
        path=Path(path)
        if path.is_dir():path=path/'timing/summary.json'
        if not path.exists():continue
        if path.resolve() in seen:continue
        seen.add(path.resolve())
        # speed2_on is the preserved instrumentation-halt fixture, not valid C.
        if 'speed2_on' in path.parts and 'speed2_on_v2' not in path.parts:
            raise ValueError('Invalid instrumentation-halt speed2_on explicitly excluded')
        valid.append((path,read_json(path)));inputs.add(path)
    if not valid:return None,dict(scope='No valid timing paths available; optional C plot omitted')
    totals=defaultdict(float)
    for _,doc in valid:
        for label,values in doc['groups'].items():totals[label]+=values['exclusive_total_s']
    top=sorted(totals,key=totals.get,reverse=True)[:9]
    fig,axes=plt.subplots(1,2,figsize=(13.6,5.1),constrained_layout=True)
    labels=[x.replace(' / ','\n').replace('hypothetical_continuation','hypothetical backup').replace('actual_dispatch_or_setup','actual / setup') for x in top]
    axes[0].barh(np.arange(len(top)),[totals[x] for x in top],color='#3E7DA8')
    axes[0].set_yticks(np.arange(len(top)),labels,fontsize=8);axes[0].invert_yaxis()
    axes[0].set_xlabel('Recorded EXCLUSIVE wall time [s], summed valid runs')
    axes[0].set_title('Where recorded computation is spent\nNested children removed; do not add inclusive times',loc='left',fontweight='bold')
    colors={'nominal':'#697D91','active_over_01Nm':'#B43F77','retry':'#D28C31'}
    display={'nominal':'nominal','active_over_01Nm':'active >0.01N·m','retry':'retry'}
    records=[]
    for i,(path,doc) in enumerate(valid):
        run=path.parent.parent.name
        for j,(kind,color) in enumerate(colors.items()):
            d=doc['decision_groups'].get(kind,{}).get('candidate',{})
            if not d.get('n'):continue
            x=i+(j-1)*.24;value=d['median_ms']
            axes[1].bar(x,value,width=.22,color=color,label=display[kind] if not any(x['kind']==kind for x in records) else None)
            axes[1].annotate('n='+str(d['n']),(x,value),xytext=(0,3),textcoords='offset points',ha='center',fontsize=7)
            records.append(dict(run=run,kind=kind,n=d['n'],candidate_median_ms=value,
                candidate_distribution=d,nominal_through_candidate_distribution=doc['decision_groups'][kind].get('nominal_through_candidate')))
    axes[1].set_xticks(np.arange(len(valid)),[p.parent.parent.name for p,_ in valid],rotation=20,ha='right')
    axes[1].set_yscale('log');axes[1].set_ylabel('Candidate wall time median [ms], log scale')
    axes[1].axhline(1,color='#888888',ls=':',lw=.8);axes[1].axhline(2,color='#888888',ls=':',lw=.8)
    axes[1].set_title('Chronological candidate calls\nAttempted forecasts; applied status requires tape match',loc='left',fontweight='bold')
    handles,labels=axes[1].get_legend_handles_labels()
    if handles:axes[1].legend(handles,labels,fontsize=8)
    for ax in axes:_clean_axes(ax)
    path=out/'runtime_exclusive_and_medians.png';_save(fig,path)
    return path,dict(valid_timing_paths=[str(p.resolve()) for p,_ in valid],
        excluded='ab/speed2_on instrumentation halt',top_exclusive_seconds={k:totals[k] for k in top},candidate_medians=records,
        total_recorded_exclusive_seconds=sum(totals.values()),
        top_exclusive_fractions={k:totals[k]/sum(totals.values()) for k in top},
        scope='Instrumented finite synchronous offline measurements; no realtime or WCET claim. Optional counterfactual/offline metrics labelled separately.')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--checkpoint',type=Path,default=DEFAULT)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--timing',type=Path,action='append',help='additional valid timing run directory, appended to four explicit A/B runs')
    p.add_argument('--skip-runtime',action='store_true');args=p.parse_args(argv)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size':9,'axes.titlesize':10,'axes.labelsize':9,'legend.fontsize':8,
        'font.family':'DejaVu Sans','axes.unicode_minus':True})
    out=args.out;out.mkdir(parents=True,exist_ok=False);inputs=set();figures=[];data={}
    path,data['historical_joint7']=plot_conflicts(args.checkpoint,out,inputs);figures.append(path)
    path,data['historical_speed2x']=plot_speed_rejection(args.checkpoint,out,inputs);figures.append(path)
    if not args.skip_runtime:
        timings=[args.checkpoint/'ab'/name for name in ('speed2_on_v2','speed2_off','speed1p5_on','speed1p5_off')]+(args.timing or [])
        path,data['runtime']=plot_runtime(args.checkpoint,out,inputs,timings)
        if path is not None:figures.append(path)
    command=shlex.join([sys.executable,'-m','kuka_table_sim.qp_audit_plots',*(sys.argv[1:] if argv is None else argv)])
    (out/'plot_data.json').write_text(json.dumps(data,indent=2)+'\n')
    (out/'REPRODUCE.txt').write_text(command+'\n')
    source=Path(__file__).resolve()
    manifest=dict(schema='kuka-audit-scientific-plots-v1',command=command,source_path=str(source),source_sha256=sha(source),
        inputs=[dict(path=str(x.resolve()),bytes=x.stat().st_size,sha256=sha(x)) for x in sorted(inputs)],
        figures=[dict(path=str(x.resolve()),bytes=x.stat().st_size,sha256=sha(x)) for x in figures],
        distinction='Actual executed paths, uncommitted forecasts and diagnostic native replay are labelled separately; no new simulation.')
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(dict(figures=manifest['figures'],manifest=str((out/'manifest.json').resolve()))))


if __name__=='__main__':main()
