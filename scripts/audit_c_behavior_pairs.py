"""Audit actual C rows; FK only, no controller/plant stepping or reclassification."""
import csv
import hashlib
import json
import os
from pathlib import Path
from collections import Counter
import numpy as np
import mujoco

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/track-compliance/outputs/force_field_v1/behavior_pairs'
os.environ.setdefault('MPLCONFIGDIR',str(OUT/'mplconfig'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from kuka_table_sim.force_field import ForceFieldConfig,ForceObservation,velocity_field,validate_record
from kuka_table_sim.oracle_physics import HumanPort
from kuka_table_sim.scene import ArmIndex
from kuka_table_sim.energy_state import HybridSnapshot,controller_from_bytes
from kuka_table_sim.demo_runtime import controller_state_hash
from kuka_table_sim.dual_fast_step import FastLimits


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def plain(x):
    if isinstance(x,np.ndarray):return plain(x.tolist())
    if isinstance(x,np.generic):return plain(x.item())
    if isinstance(x,float) and not np.isfinite(x):return None
    if isinstance(x,dict):return {str(k):plain(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [plain(v) for v in x]
    return x
def write(p,v):Path(p).write_text(json.dumps(plain(v),indent=2,allow_nan=False)+'\n')
def stats(x):
    a=np.asarray(x,float)
    return dict(n=len(a),median=float(np.median(a)),p95=float(np.quantile(a,.95)),maximum=float(a.max())) if len(a) else dict(n=0)
def point_at(d,t):return np.array([np.interp(t,d['point_times'],d['point_all'][:,j]) for j in range(3)])
def first_reason(value):
    if isinstance(value,dict):
        if 'row' in value:return {k:value.get(k) for k in ['kind','row','phase','time_s','residual','tolerance']}
        for k in ['first_failure','detail','trials','reason']:
            if k in value:
                result=first_reason(value[k])
                if result is not None:return result
        if 'stage' in value:return dict(stage=value['stage'],reason=value.get('reason'))
    if isinstance(value,list):
        for v in value:
            result=first_reason(v)
            if result is not None:return result
    return None


def window_metrics(d,start,end):
    a=d['a'];mask=(a['t']>=start-1e-9)&(a['t']<end-1e-9);active=mask&d['active'];n=int(mask.sum())
    result=dict(samples=n,duration_s=n*d['dt'],start_s=start,end_s=end,
        active_samples=int(active.sum()),active_s=float(active.sum()*d['dt']))
    if not n:return result
    result.update(force_norm_mean_N=float(d['norm'][mask].mean()),force_norm_max_N=float(d['norm'][mask].max()),
        force_world_mean_N=a['human_force'][mask].mean(axis=0),velocity_world_mean_mm_s=1000*a['human_velocity'][mask].mean(axis=0),
        target_world_mean_mm_s=1000*d['target'][mask].mean(axis=0),
        normal_force_mean_N=float(a['task_force'][mask,2].mean()),normal_force_max_N=float(a['task_force'][mask,2].max()),
        normal_force_std_N=float(a['task_force'][mask,2].std()),normal_force_under5_fraction=float(np.mean(a['task_force'][mask,2]<5.)),
        normal_force_over15_s=float(np.sum(a['task_force'][mask,2]>15.)*d['dt']),
        point_displacement_world_mm=1000*(point_at(d,end)-point_at(d,start)),
        fixed_input_direction_displacement_mm=float(1000*(point_at(d,end)-point_at(d,start))@d['input_direction']),
        reference_phase_advance_rad=float(np.ptp(a['reference_phase_rad'][mask])),
        TCP_horizontal_speed_mean_mm_s=float(1000*np.linalg.norm(d['tcp_v'][mask,:2],axis=1).mean()),
        mode_duration_s={str(m):float(np.sum(mask&(d['modes']==m))*d['dt']) for m in np.unique(d['modes'][mask])},
        outgoing_human_signed_work_J=float(a['p_H'][mask].sum()*d['dt']),
        outgoing_human_positive_work_J=float(np.maximum(a['p_H'][mask],0).sum()*d['dt']))
    if active.any():
        result.update(positive_force_direction_velocity_fraction=float(np.mean(d['parallel'][active]>0.)),
            above_0p1_mm_s_force_direction_fraction=float(np.mean(d['parallel'][active]>.0001)),
            force_direction_velocity_mean_mm_s=float(1000*d['parallel'][active].mean()),
            force_direction_travel_mm=float(1000*d['parallel'][active].sum()*d['dt']),
            target_error_RMS_mm_s=float(1000*np.sqrt(np.mean(np.sum((a['human_velocity'][active]-d['target'][active])**2,axis=1)))),
            force_direction_travel_by_mode_mm={str(m):float(1000*d['parallel'][active&(d['modes']==m)].sum()*d['dt']) for m in np.unique(d['modes'][mask])})
    return result


def load_run(record,plan):
    p=Path(record['out']);cfg=record['config'];summary=json.loads((p/'summary.json').read_text())
    execution=json.loads((p/'EXECUTION.json').read_text());assert execution['source_commit']==plan['source_commit']
    assert execution['source_hashes']==plan['sources']
    with np.load(p/'physical_log.npz',allow_pickle=False) as z:a={k:z[k].copy() for k in z.files}
    ticks=json.loads((p/'ticks.json').read_text());events=json.loads((p/'events.json').read_text())
    inputs=json.loads((p/'inputs.json').read_text());attempts=json.loads((p/'attempts.json').read_text())
    assert len(inputs)==1
    model=mujoco.MjModel.from_binary_path(str(p/'native_model.mjb'));data=mujoco.MjData(model)
    dt=float(model.opt.timestep);arm=ArmIndex.from_model(model);tcp=model.site('tcp').id
    port=HumanPort(model,cfg['human_body'],cfg['human_local']);N=len(a['t']);tcp_x=np.empty((N,3));tcp_v=np.empty((N,3))
    point_error=velocity_error=0.;jp=np.zeros((3,model.nv))
    for i in range(N):
        data.qpos[:]=a['q'][i];data.qvel[:]=a['qvel'][i]
        mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        x,v,*_=port.sample(data,np.zeros(3));point_error=max(point_error,float(abs(x-a['human_point'][i]).max()))
        velocity_error=max(velocity_error,float(abs(v-a['human_velocity'][i]).max()))
        mujoco.mj_jacSite(model,data,jp,None,tcp);tcp_x[i]=data.site_xpos[tcp];tcp_v[i]=jp@data.qvel
    data.qpos[:]=a['q_end'][-1];mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
    endpoint=port.sample(data,np.zeros(3))[0]
    assert point_error<1e-12 and velocity_error<1e-12
    modes=np.repeat(np.array([r['mode'] for r in ticks]),4);assert len(modes)==N
    assert np.max(abs(a['t'][::4]-np.array([r['t_s'] for r in ticks])))<1e-9
    assert np.max(abs((a['t_end']-a['t'])-dt))<1e-12
    field=ForceFieldConfig(enabled=True);target=np.empty((N,3));weights=np.empty(N)
    for i in range(N):
        obs=ForceObservation(float(a['t'][i]),cfg['human_body'],tuple(cfg['human_local']),tuple(a['human_force'][i]),'simulated_current_force')
        f=velocity_field(field,obs);target[i]=f['target_world_m_s'];weights[i]=f['w_effective']
    # Independent vector formula checks the diagnostic target, including OFF.
    norm=np.linalg.norm(a['human_force'],axis=1);u=np.clip((norm-.1)/.9,0,1);activation=u**3*(10-15*u+6*u*u)
    gamma=np.divide(activation*.04*np.tanh(.01*norm/.04),norm,out=np.zeros_like(norm),where=norm>0)
    target_error=float(abs(target-gamma[:,None]*a['human_force']).max());assert target_error<1e-15
    active=norm>.1;unit=np.divide(a['human_force'],norm[:,None],out=np.zeros_like(a['human_force']),where=norm[:,None]>0)
    parallel=np.sum(unit*a['human_velocity'],axis=1)
    actual_objective_records=0
    for k,row in enumerate(ticks):
        obj=row.get('qp',{}).get('objective')
        if obj is None:continue
        if obj['field']['active']:
            i=4*k;sample=ForceObservation(float(a['t'][i]),cfg['human_body'],tuple(cfg['human_local']),tuple(a['human_force'][i]),'simulated_current_force')
            validate_record(obj,ForceFieldConfig(**cfg['force_field']),sample,obj['snapshot_sha256'],a['tau_a'][i])
            actual_objective_records+=1
    incoming=a['p_H']+np.sum(a['human_force']*a['human_velocity'],axis=1)
    actuator=a['P_a']-np.sum(a['tau_a']*a['qvel'],axis=1)
    assert np.max(abs(incoming))<1e-12 and np.max(abs(actuator))<1e-12
    assert not a['c_T'].any() and not a['c_R'].any()
    paid=sum(float(x['delta_J']) for x in json.loads((p/'transfers.json').read_text()))
    E_closure=float(a['b_E'][-1]-cfg['b_E0_J']+a['W_E_debit_J'].sum()+a['spill_E_J'].sum()+paid)
    H_closure=float(a['B_H'][-1]-cfg['B_H0_J']+a['p_H'].sum()*dt+a['spill_H_J'].sum()-paid)
    assert max(abs(E_closure),abs(H_closure))<1e-10
    previous=np.vstack((HybridSnapshot.load(p/'initial.npz').previous,a['tau_a'][::4][:-1]))
    utilization=abs(a['tau_a'][::4]-previous)/(np.asarray(FastLimits().slew_Nm_s)*.001)
    candidates=[r['qp'] for r in ticks if r.get('qp') and r['mode']=='Track']
    solved=[r for r in candidates if r.get('status')=='solved'];active_qp=[r for r in solved if r.get('objective',{}).get('field',{}).get('active')]
    first_rejected=next((x for x in attempts if x.get('reason')=='proposal_rejected_stored_fallback'),None)
    direction=np.asarray(cfg['planar_direction_world']);direction=direction/np.linalg.norm(direction)
    d=dict(a=a,dt=dt,modes=modes,norm=norm,active=active,target=target,weights=weights,parallel=parallel,
        tcp_x=tcp_x,tcp_v=tcp_v,input_direction=direction,
        point_times=np.r_[a['t'],a['t_end'][-1]],point_all=np.vstack((a['human_point'],endpoint)))
    start,end=inputs[0]['time_s'],inputs[0]['end_s'];observed_end=float(a['t_end'][-1]);t0=summary['initial_time_s']
    windows={name:window_metrics(d,l,r) for name,l,r in [('pre_force',max(t0,start-.1),start),('interaction',start,min(end,observed_end)),('post_release',end,min(end+.3,observed_end)),('all_post_release',end,observed_end)]}
    post=(a['t']>=end-1e-9)
    rebound=max(0.,float(-np.min((a['human_point'][post]-point_at(d,end))@direction)*1000)) if post.any() else None
    timings=dict(actual_Track_candidate_elapsed_s=stats([r['elapsed_s'] for r in candidates if 'elapsed_s' in r]),
        actual_noncheap_candidate_elapsed_s=stats([r['elapsed_s'] for r in solved]),
        active_field_candidate_elapsed_s=stats([r['elapsed_s'] for r in active_qp]),
        actual_noncheap_solver_s=stats([r['solver_timings_s']['total'] for r in solved if 'solver_timings_s' in r]),
        active_field_solver_s=stats([r['solver_timings_s']['total'] for r in active_qp if 'solver_timings_s' in r]))
    phase_advance_post=windows['post_release'].get('reference_phase_advance_rad',0.)
    track_post=windows['post_release'].get('mode_duration_s',{}).get('Track',0.)
    metrics=dict(key=record['key'],source_commit=plan['source_commit'],prefix_verified=summary['prefix_verified'],
        runner_first_failure=summary['first_failure'],full_mission_passed=summary['passed'],final_mode=summary['final_mode'],
        executed_native_rows=N,executed_duration_s=N*dt,observation_extension_s=max(0.,summary['duration_s']-2.),
        initial_time_s=t0,input_start_s=start,input_end_s=end,observed_end_s=observed_end,
        post_release_observed_s=max(0.,observed_end-end),mode_duration_s={str(m):int(np.sum(modes==m))*dt for m in np.unique(modes)},
        active_interval_s=[float(a['t'][active][0]),float(a['t_end'][active][-1])] if active.any() else None,
        force_world_direction_definition='current actual human-on-robot force; positive fraction uses norm>0.1N',
        windows=windows,release_rebound_against_declared_offset_direction_mm=rebound,
        task_reference_motion_observed_post_release=bool(track_post>=.1 and phase_advance_post>.001),
        min_E_available_J=float(a['b_E'].min()),min_H_mJ=float(a['B_H'].min()*1000),
        outgoing_human_signed_work_J=float(a['p_H'].sum()*dt),outgoing_human_positive_work_J=float(np.maximum(a['p_H'],0).sum()*dt),
        actuator_signed_work_J=float(a['P_a'].sum()*dt),signed_gravity_exchange_J=float(a['delta_U_g_J'].sum()),
        paid_transfer_J=paid,task_credit_J=0.,recovery_credit_J=0.,maximum_ledger_closure_J=float(abs(a['ledger_error']).max()),
        normal_force_max_N=float(a['task_force'][:,2].max()),normal_force_over15_s=float(np.sum(a['task_force'][:,2]>15.)*dt),
        normal_force_peak_time_s=float(a['t'][np.argmax(a['task_force'][:,2])]),normal_force_peak_mode=str(modes[np.argmax(a['task_force'][:,2])]),
        normal_force_over15_by_mode_s={str(m):float(np.sum((a['task_force'][:,2]>15.)&(modes==m))*dt) for m in np.unique(modes)},
        primary_Level1_optimum=stats([r['diagnostics']['level1_optimum'] for r in solved]),
        actual_QP_slack_max=[max([r['slack'][j] for r in solved],default=0.) for j in range(2)],
        active_affine_hard_rows=dict(Counter(n for r in candidates for n in r.get('active_rows',[]))),
        active_soft_rows=dict(Counter(n for r in candidates for n in r.get('active_soft_rows',[]))),
        slew_max_fraction=float(utilization.max()),slew_bound_fast_intervals=int(np.sum(np.any(utilization>=1-1e-7,axis=1))),
        amplitude_max_fraction=float(np.max(abs(a['tau_a'])/arm.torque_limit)),
        first_rejection_time_s=None if first_rejected is None else first_rejected['time_s'],
        first_rejected_prediction_time_s=None if first_rejected is None else first_rejected['detail'].get('time_s', (first_reason(first_rejected['detail']) or {}).get('time_s')),
        first_rejection_reason=None if first_rejected is None else first_reason(first_rejected['detail']),
        actual_mode_changes=[dict(time_s=ticks[i]['t_s'],mode=r['mode']) for i,r in enumerate(ticks) if i==0 or r['mode']!=ticks[i-1]['mode']],
        timings=timings)
    checks=dict(human_point_FK_max_error_m=point_error,human_velocity_FK_max_error_m_s=velocity_error,
        target_formula_max_error_m_s=target_error,human_power_identity_max_error_W=float(abs(incoming).max()),
        actuator_power_identity_max_error_W=float(abs(actuator).max()),E_closure_J=E_closure,H_closure_J=H_closure,
        actual_objective_records_exact=actual_objective_records,credits_exact_zero=True,
        raw_npz_sha256=sha(p/'physical_log.npz'),raw_ticks_sha256=sha(p/'ticks.json'))
    assert metrics['min_E_available_J']==summary['minimum_balances_J'][0]
    assert metrics['min_H_mJ']==summary['minimum_balances_J'][1]*1000
    derived=OUT/'derived';derived.mkdir(exist_ok=True)
    np.savez_compressed(derived/(record['key']+'.npz'),t=a['t'],force=a['human_force'],velocity=a['human_velocity'],target=target,
        force_norm=norm,active=active,parallel=parallel,weights=weights,point=a['human_point'],TCP=tcp_x,TCP_velocity=tcp_v,
        E=a['b_E'],H=a['B_H'],Fn=a['task_force'][:,2],mode=modes,reference_phase=a['reference_phase_rad'],
        signed_active_travel_mm=np.cumsum(np.where(active,parallel,0))*dt*1000)
    return d,metrics,checks


def plot_pair(pair,data,metrics,comparison):
    fig,axes=plt.subplots(6,1,figsize=(10,14),sharex=True,layout='constrained')
    fn_axis=axes[0].twinx();fn_axis.set_ylabel('Actual table Fn (N)')
    colors={'OFF':'#446b95','ON':'#d55e36'};mode_values={'Track':0,'Brake':1,'Yield':2,'Recover':3,'TerminalYield':4,'TerminalE':5,'Halt':6}
    for arm in ['OFF','ON']:
        key=pair+'_'+arm;d=data[key];m=metrics[key];t=d['a']['t']-m['initial_time_s'];color=colors[arm]
        axes[0].plot(t,d['norm'],color=color,label=arm+' |human force|')
        fn_axis.plot(t,d['a']['task_force'][:,2],color=color,ls='--',alpha=.7,label=arm+' table Fn')
        axes[1].plot(t,d['parallel']*1000,color=color,label=arm+' point velocity along force')
        target_parallel=np.sum(d['target']*np.divide(d['a']['human_force'],d['norm'][:,None],out=np.zeros_like(d['target']),where=d['norm'][:,None]>0),axis=1)
        axes[1].plot(t,target_parallel*1000,color=color,ls='--',label=arm+' current-force diagnostic target')
        axes[2].plot(t,np.cumsum(np.where(d['active'],d['parallel'],0))*d['dt']*1000,color=color,label=arm)
        axes[3].plot(t,d['a']['b_E'],color=color,label=arm)
        axes[4].plot(t,d['a']['B_H']*1000,color=color,label=arm)
        axes[5].step(t,[mode_values[str(x)]+(.06 if arm=='ON' else -.06) for x in d['modes']],where='post',color=color,label=arm)
        if m['first_rejection_time_s'] is not None:
            for ax in axes:ax.axvline(m['first_rejection_time_s']-m['initial_time_s'],color=color,ls=':',lw=.9)
    off=metrics[pair+'_OFF'];left=off['input_start_s']-off['initial_time_s'];right=off['input_end_s']-off['initial_time_s']
    for ax in axes:
        ax.axvspan(left,right,color='gray',alpha=.10);ax.grid(alpha=.25);ax.legend(fontsize=8,loc='best')
    fn_axis.axhline(15,color='black',ls=':',lw=.8);fn_axis.legend(fontsize=8,loc='upper right')
    axes[0].legend(fontsize=8,loc='upper left')
    for arm in ['OFF','ON']:
        key=pair+'_'+arm;d=data[key];m=metrics[key]
        fixed=(d['a']['human_point']-point_at(d,m['input_start_s']))@d['input_direction']*1000
        axes[2].plot(d['a']['t']-m['initial_time_s'],fixed,color=colors[arm],ls='--',alpha=.7,label=arm+' fixed-offset projection')
    axes[2].legend(fontsize=8,loc='best')
    for ax,label in zip(axes,['Human force (N)','Velocity (mm/s)','Travel / projection (mm)','Available E (J)','H (mJ)','Actual mode']):ax.set_ylabel(label)
    axes[5].set_yticks(range(4),['Track','Brake','Yield','Recover']);axes[5].set_xlabel('Time from actual source (s)')
    fig.suptitle(pair+': actual execution; diagnostic target also shown OFF\nShading: prescribed hand window. Dotted: rejected proposal / stored fallback. Target is not executed in Brake/Yield.')
    plots=OUT/'plots';plots.mkdir(exist_ok=True)
    fig.savefig(plots/(pair+'.png'),dpi=170);fig.savefig(plots/(pair+'.pdf'));plt.close(fig)


def main():
    assert (OUT/'process_results.json').exists(),'wait for all four workers before analysis'
    plan=json.loads((OUT/'PLAN.json').read_text());process=json.loads((OUT/'process_results.json').read_text())
    assert len(process)==4 and all(x['exit_code']==0 and not x['timed_out'] for x in process)
    for name,expected in plan['sources'].items():assert sha(ROOT/name)==expected
    for item in plan['inputs']:assert sha(item['copy'])==item['sha256']
    data={};metrics={};checks={};pairs={}
    for record in plan['runs']:
        d,m,c=load_run(record,plan);data[record['key']]=d;metrics[record['key']]=m;checks[record['key']]=c
    for pair in ['S4_oblique','S3_normal']:
        off,on=data[pair+'_OFF'],data[pair+'_ON'];om,nm=metrics[pair+'_OFF'],metrics[pair+'_ON']
        h0=HybridSnapshot.load(OUT/'runs'/str(pair+'_OFF')/'initial.npz');h1=HybridSnapshot.load(OUT/'runs'/str(pair+'_ON')/'initial.npz')
        assert np.array_equal(h0.plant,h1.plant) and np.array_equal(h0.previous,h1.previous) and np.array_equal(h0.energy,h1.energy)
        c0,c1=controller_from_bytes(h0.controller,None),controller_from_bytes(h1.controller,None);del c1.force_field_config
        assert controller_state_hash(c0)==controller_state_hash(c1)
        release=om['input_end_s'];delta=point_at(on,release)-point_at(off,release)
        common=(off['a']['t']<=om['initial_time_s']+2.+1e-9)
        on_TCP=np.array([np.interp(off['a']['t'][common],on['a']['t'],on['tcp_x'][:,j]) for j in range(3)]).T
        tcp_delta=on_TCP-off['tcp_x'][common]
        reference_delta=np.interp(off['a']['t'][common],on['a']['t'],on['a']['reference_phase_rad'])-off['a']['reference_phase_rad'][common]
        pairs[pair]=dict(initial_physics_controller_history_previous_banks_match=True,
            hand_law_shared_realized_force_may_differ=True,release_point_ON_minus_OFF_world_mm=delta*1000,
            release_point_ON_minus_OFF_norm_mm=float(np.linalg.norm(delta)*1000),
            release_point_ON_minus_OFF_input_direction_mm=float(delta@off['input_direction']*1000),
            common_2s_TCP_deviation_max_mm=float(np.linalg.norm(tcp_delta,axis=1).max()*1000),
            common_2s_reference_phase_deviation_max_rad=float(abs(reference_delta).max()))
        plot_pair(pair,data,metrics,pairs[pair])
    write(OUT/'METRICS.json',dict(source_commit=plan['source_commit'],runs=metrics,pairs=pairs,
        definitions=dict(active_force='norm(actual human force)>0.1N',positive_fraction='current actual force direction dot actual human point velocity > 0',
            target='default enabled field evaluated from each current actual force, including OFF; diagnostic in non-Track modes',
            projected_travel='integral of force-direction velocity over active actual samples; no rejected predictions included',
            units='velocity mm/s, travel mm; bank E J, H mJ',rebound='negative displacement after release along declared world anchor-offset direction')))
    columns=['run','duration_s','active_s','positive_fraction','travel_mm','target_RMS_mm_s','min_E_J','min_H_mJ','Fn_max_N','over15_s','final_mode','paid_J']
    with (OUT/'TABLE.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(columns)
        for key,m in metrics.items():
            w=m['windows']['interaction'];writer.writerow([key,m['executed_duration_s'],w['active_s'],w.get('positive_force_direction_velocity_fraction'),
                w.get('force_direction_travel_mm'),w.get('target_error_RMS_mm_s'),m['min_E_available_J'],m['min_H_mJ'],m['normal_force_max_N'],m['normal_force_over15_s'],m['final_mode'],m['paid_transfer_J']])
    # Read back saved derived arrays and independently recheck table statistics.
    with (OUT/'TABLE.csv').open() as f:table={r['run']:r for r in csv.DictReader(f)}
    for key,m in metrics.items():
        with np.load(OUT/'derived'/str(key+'.npz'),allow_pickle=False) as z:
            mask=(z['t']>=m['input_start_s']-1e-9)&(z['t']<m['input_end_s']-1e-9)&z['active']
            assert float(table[key]['travel_mm'])==float(z['parallel'][mask].sum()*.00025*1000)
            assert float(table[key]['positive_fraction'])==float(np.mean(z['parallel'][mask]>0))
            assert np.array_equal(z['velocity'],data[key]['a']['human_velocity'])
            assert np.array_equal(z['force'],data[key]['a']['human_force'])
    write(OUT/'READBACK.json',dict(status='PASS',source_commit=plan['source_commit'],runs=checks,
        paired_initial_conditions_exact=True,table_derived_raw_readback=True,plot_data='derived/*.npz; every plotted sample is an actual native row',
        plots={str(p.relative_to(OUT)):sha(p) for p in (OUT/'plots').glob('*')},
        statistical_scope='four deterministic finite simulations; no probability/hardware/global guarantee'))
    print(json.dumps(plain(dict(table=list(table.values()),pairs=pairs)),indent=2))


if __name__=='__main__':main()
