"""Independent saved-data readout for the planar-link4 Track-floor experiment.

Only FK/Jacobians and recorded native channels are evaluated. No dynamics,
controller, candidate acceptance, account reset, smoothing or synthetic guard.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()


def intervals(mask,time,end):
    """Exact native-node contiguous intervals; no interpolation at boundaries."""
    ids=np.flatnonzero(np.asarray(mask,bool));time,end=map(np.asarray,(time,end))
    if not len(ids):return []
    return [dict(start_s=float(time[g[0]]),end_s=float(end[g[-1]]),native_samples=int(len(g)),
        duration_s=float(len(g)*.00025))
        for g in np.split(ids,np.flatnonzero(np.diff(ids)>1)+1)]


def contact_metrics(fn,mask,time,end,threshold_N=.001):
    """Positive task contact is Fn>threshold, independent of human activity."""
    fn=np.asarray(fn,float);mask=np.asarray(mask,bool);positive=mask&(fn>threshold_N)
    values=fn[mask]
    return dict(predicate=f'native task Fn > {threshold_N:g} N',threshold_N=float(threshold_N),
        total_native_samples=int(mask.sum()),positive_native_samples=int(positive.sum()),
        positive_duration_s=float(positive.sum()*.00025),
        nonpositive_duration_s=float((mask&~positive).sum()*.00025),
        positive_fraction=float(positive.sum()/mask.sum()) if mask.any() else None,
        force_range_N=[float(values.min()),float(values.max())] if len(values) else None,
        positive_intervals=intervals(positive,time,end),
        nonpositive_intervals=intervals(mask&~positive,time,end))


def guard_records(ticks,events):
    """Only explicit actual guard events establish a guard, never a plot hit."""
    tt=np.asarray([row['t_s'] for row in ticks]);result=[];seen=set()
    for event in events:
        kind=event.get('kind')
        if kind not in ('human_guard_brake','controller_guard_terminal_latch') or kind in seen:continue
        seen.add(kind);now=float(event['time']);i=int(np.argmin(abs(tt-now)))
        if abs(tt[i]-now)>1e-9:raise ValueError('actual guard must have its exact fast tick')
        row=ticks[i];col=1 if kind=='human_guard_brake' else 0
        bank=np.asarray(row['actual_balances_J'],float);raw=np.asarray(row['raw_theta_J'],float)
        R=np.asarray(row['reserves_J'],float);previous=ticks[i-1] if i else None
        result.append(dict(kind=kind,time_s=now,channel='H' if col else 'E',
            bank_J=float(bank[col]),raw_switch_J=float(raw[col]),reserve_J=float(R[col]),
            shaped_QP_J=float(row['theta_qp_J'][col]),margin_J=float(bank[col]-raw[col]),
            previous_margin_J=None if previous is None else float(previous['actual_balances_J'][col]-previous['raw_theta_J'][col]),
            pre_mode=None if previous is None else previous['mode'],dispatch_mode=row['mode'],
            QP_on_guard_tick=row.get('qp_allowed') is not False,reserve_order=row.get('reserve_order'),
            reserve_age_s=row.get('reserve_age_s'),inequality_hit=bool(bank[col]<=raw[col]),
            event=event))
    return result


def actual_qp(ticks,torque):
    """Post-limit applied torque minus processed nominal, excluding held queue."""
    delta=np.zeros(len(ticks));error=0.;eligible=np.zeros(len(ticks),bool)
    for i,row in enumerate(ticks):
        qp=row.get('qp') or {}
        if row['mode']!='Track' or row.get('pending_command',False) or 'nominal_Nm' not in qp:continue
        value=float(abs(np.asarray(torque)[4*i]-np.asarray(qp['nominal_Nm'])).max())
        logged=float(row.get('qp_delta_peak_Nm',qp.get('delta_peak_Nm',np.nan)))
        error=max(error,abs(value-logged));delta[i]=value;eligible[i]=True
    return delta,eligible,error


def rejection_records(attempts):
    """Framework fallback label is not proof that an optimizer was called."""
    result=[]
    for row in attempts:
        if row.get('reason')!='proposal_rejected_stored_fallback':continue
        detail=row.get('detail',{});qp=detail.get('qp') or {};stage=detail.get('stage')
        if stage=='nominal_reference':category='nominal_reference_domain_failure'
        elif stage=='candidate' and detail.get('reason')=='qp_solved_rejected' and qp:
            category='solved_candidate_native_or_successor_rejection'
        else:category='other_rejected_proposal'
        result.append(dict(actual_dispatch_time_s=row.get('time_s'),future_candidate_time_s=detail.get('time_s'),
            proposal_stage=stage,category=category,reason=detail.get('reason'),
            optimizer_evidence_present=bool(qp),truth_reasons=qp.get('truth_reasons'),
            limiting_row=qp.get('verifier_limiting_row'),optimizer_level2_status=qp.get('diagnostics',{}).get('level2_status'),
            active_rows=qp.get('active_rows'),active_soft_rows=qp.get('active_soft_rows')))
    return result


def native_geometry(model_path,arrays,config,inputs):
    """Independent actual table normal, TCP velocity and link-surface force sign."""
    import mujoco
    model=mujoco.MjModel.from_binary_path(str(model_path));data=mujoco.MjData(model)
    data.qpos[:]=arrays['q'][0];mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
    table=model.geom('tabletop').id;n=data.geom_xmat[table].reshape(3,3)[:,2].copy();n/=np.linalg.norm(n)
    Pi=np.eye(3)-np.outer(n,n);sid=model.site('tcp').id;J=np.empty((3,model.nv))
    point_body=config.get('human_body',inputs[0]['body'] if inputs else 'link4')
    bid=model.body(point_body).id;normal_local=np.asarray(config.get('human_surface_normal_local',[0.,0.,1.]),float)
    normal_local/=np.linalg.norm(normal_local)
    tcp_v=np.empty((len(arrays['q']),3));surface_dot=np.empty(len(tcp_v));table_error=0.
    for i,(q,v) in enumerate(zip(arrays['q'],arrays['qvel'])):
        data.qpos[:]=q;data.qvel[:]=v;mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        mujoco.mj_jacSite(model,data,J,None,sid);tcp_v[i]=J@v
        surface_dot[i]=float(arrays['human_force'][i]@(data.xmat[bid].reshape(3,3)@normal_local))
        table_error=max(table_error,float(abs(data.geom_xmat[table].reshape(3,3)[:,2]-n).max()))
    matrix_errors=[]
    for episode in inputs:
        K,D=np.asarray(episode['K'],float),np.asarray(episode['D'],float)
        matrix_errors.append(dict(name=episode.get('name'),K_normal_operator=float(np.linalg.norm(n@K)),
            D_normal_operator=float(np.linalg.norm(n@D)),K_projection_error=float(abs(Pi@K-K).max()),
            D_projection_error=float(abs(Pi@D-D).max()),
            metadata_normal_error=None if 'table_normal_world' not in episode else float(abs(n-np.asarray(episode['table_normal_world'])).max()),
            metadata_projection_error=None if 'planar_projection_world' not in episode else float(abs(Pi-np.asarray(episode['planar_projection_world'])).max())))
    return dict(normal=n,projection=Pi,TCP_velocity=tcp_v,surface_force_dot=surface_dot,
        table_normal_change_max=table_error,matrix_errors=matrix_errors,
        model_sha256=sha(model_path),surface_normal_scope='declared audited link4 visual-mesh body normal; signed force projection is a virtual-hand push/pull diagnostic, not a native human-contact solver')


def load(source):
    source=Path(source);read=lambda name:json.loads((source/name).read_text())
    config=read('config.json')['config'];ticks=read('ticks.json');events=read('events.json');inputs=read('inputs.json')
    with np.load(source/'physical_log.npz',allow_pickle=False) as z:arrays={k:z[k].copy() for k in z.files}
    if len(arrays['t'])!=4*len(ticks):raise ValueError('native/fast records must align exactly4:1')
    return config,ticks,events,inputs,arrays


def audit(source,out,*,model_path,contact_threshold_N=.001):
    """Recompute planar forces/contact/work and bind accepted native-ledger audit."""
    from .stage11_evidence import audit as native_audit
    from .stage11_visuals import validate_gravity_channels
    from .stage9_evidence import error_metrics
    source,out,model_path=map(Path,(source,out,model_path))
    if out.exists():raise FileExistsError(out)
    config,ticks,events,inputs,a=load(source);validate_gravity_channels(a,config)
    if config.get('controller_accounting')!='gravity_settled':raise ValueError('Stage12 requires actual gravity-settled accounting')
    native_path=out.with_name(out.stem+'_native_gravity.json')
    native=native_audit(source,native_path,model_path=model_path)
    g=native_geometry(model_path,a,config,inputs);n=g['normal'];t=a['t'];te=a['t_end'];dt=.00025
    modes=np.repeat(np.asarray([row['mode'] for row in ticks]),4);track=modes=='Track'
    active=np.zeros(len(t),bool)
    for ep in inputs:active|=(t>=float(ep['time_s'])-1e-9)&(t<float(ep['end_s'])-1e-9)
    force=np.asarray(a['human_force']);magnitude=np.linalg.norm(force,axis=1);oop=force@n
    fn=np.asarray(a['task_force'])@n;guards=guard_records(ticks,events)
    human=next((x for x in guards if x['channel']=='H'),None)
    failures=[x for x in events if x.get('kind')=='candidate_failure']
    stop=min([x['time_s'] for x in guards]+[float(x['time']) for x in failures]+[float(te[-1])])
    before=(t<stop-1e-9)&track;delta,eligible,delta_error=actual_qp(ticks,a['tau_a'])
    native_delta=np.repeat(delta,4);eligible=np.repeat(eligible,4)
    phase=np.repeat(np.asarray([row.get('phase',np.nan) for row in ticks],float),4)
    angle=phase+float(json.loads((source/'config.json').read_text()).get('circle',{}).get('orientation_rad',0.))
    tangent=np.c_[-np.sin(angle),np.cos(angle),np.zeros(len(angle))]
    tcp_tangent=np.einsum('ij,ij->i',g['TCP_velocity'],tangent)
    nominal_speed=2*np.pi*.1/30.;qual=active&track&eligible&(native_delta>.01)&(tcp_tangent>.2*nominal_speed)
    incoming=qual&(np.asarray(a['p_H'])<0)
    raw=np.asarray([row['raw_theta_J'] for row in ticks],float);R=np.asarray([row['reserves_J'] for row in ticks],float)
    eta=np.asarray([config['eta_E_J'],config['eta_H_J']]);threshold_error=float(abs(raw-R-eta).max())
    sign_error=float(abs(np.einsum('ij,ij->i',force,a['human_velocity'])+a['p_H']).max())
    matrix_error=max([max(x['K_normal_operator'],x['D_normal_operator'],x['K_projection_error'],x['D_projection_error']) for x in g['matrix_errors']],default=0.)
    nonzero=active&(magnitude>1e-12);surface=g['surface_force_dot'][nonzero]
    before_v=tcp_tangent[before];normal_motion=(a['human_point']-a['human_point'][0])@n
    checks=dict(native_ledger_point_actuator_and_physical_audit=native['passed'],
        table_world_normal_fixed=g['table_normal_change_max']<=1e-12,
        actual_force_strictly_in_table_plane=bool(abs(oop).max(initial=0.)<=1e-9),
        installed_spring_damper_and_derivatives_have_no_normal_action=matrix_error<=1e-9,
        recorded_plane_metadata_matches_compiled_table=all(x['metadata_normal_error'] is not None and x['metadata_normal_error']<=1e-12 and x['metadata_projection_error'] is not None and x['metadata_projection_error']<=1e-12 for x in g['matrix_errors']),
        outgoing_human_power_sign=sign_error<=1e-10,
        actual_post_limit_QP_metadata=delta_error<=1e-9,
        raw_switch_is_same_trajectory_reserve_plus_margin=threshold_error<=1e-10,
        no_actual_zero_floor_violation=bool(a['b_E'].min()>=0 and a['B_H'].min()>=0),
        explicit_actual_guards_obey_inequality=all(x['inequality_hit'] and not x['QP_on_guard_tick'] for x in guards))
    attempt_path=source/'attempts.json'
    reject=rejection_records(json.loads(attempt_path.read_text())) if attempt_path.exists() else []
    pulse=[]
    for ep in inputs:
        mask=(t>=float(ep['time_s'])-1e-9)&(t<float(ep['end_s'])-1e-9)
        pulse.append(dict(name=ep.get('name'),start_s=ep['time_s'],end_s=ep['end_s'],native_samples=int(mask.sum()),
            force_peak_N=float(magnitude[mask].max()) if mask.any() else None,
            force_RMS_N=float(np.sqrt(np.mean(magnitude[mask]**2))) if mask.any() else None,
            initial_direction_world=ep.get('initial_offset_direction_world'),
            native_max_abs_force_dot_table_normal_N=float(abs(oop[mask]).max()) if mask.any() else None,
            signed_outgoing_work_J=float(a['p_H'][mask].sum()*dt),positive_outgoing_work_J=float(np.maximum(a['p_H'][mask],0).sum()*dt),
            Track_force_error=error_metrics(fn[mask&track],np.full(int((mask&track).sum()),10.),t[mask&track]),
            contact=contact_metrics(fn,mask,t,te,contact_threshold_N)))
    WH=np.cumsum(a['p_H']*dt)
    result=dict(schema='stage12-independent-planar-contact-readout-v1',passed=all(checks.values()),checks=checks,
        reader=dict(path=str(Path(__file__).resolve()),sha256=sha(__file__)),
        source=str(source.resolve()),native_audit=dict(path=str(native_path.resolve()),sha256=sha(native_path)),
        actual_interval_s=[float(t[0]),float(te[-1])],duration_s=float(te[-1]-t[0]),native_samples=len(t),native_dt_s=dt,
        Track_force_low_N=config.get('Track_force_low_N',6.),Track_force_lower_enabled=config.get('Track_force_low_N',6.) is not None,
        table_normal_world=n.tolist(),planar_projection_world=g['projection'].tolist(),model_sha256=g['model_sha256'],
        matrix_projection_checks=g['matrix_errors'],actual_max_abs_force_dot_table_normal_N=float(abs(oop).max(initial=0.)),
        actual_out_of_plane_force_RMS_N=float(np.sqrt(np.mean(oop*oop))),
        signed_human_power_max_error_W=sign_error,actual_QP_delta_max_error_Nm=delta_error,
        actual_H_guard=human,H_guard_observed=human is not None,actual_guard_events=guards,
        raw_threshold_R_plus_eta_max_error_J=threshold_error,
        first_stop_or_guard_time_s=stop,candidate_failures=failures,stored_fallback_proposal_rejections=reject,
        solved_candidate_rejections=[row for row in reject if row['category']=='solved_candidate_native_or_successor_rejection'],
        Fn_all_range_N=[float(fn.min()),float(fn.max())],contact_all=contact_metrics(fn,np.ones(len(t),bool),t,te,contact_threshold_N),
        actual_Track_below_legacy6N=dict(native_samples=int((track&(fn<6.-1e-7)).sum()),
            duration_s=float((track&(fn<6.-1e-7)).sum()*.00025),
            intervals=intervals(track&(fn<6.-1e-7),t,te)),
        contact_before_stop_in_Track=contact_metrics(fn,before,t,te,contact_threshold_N),
        contact_in_active_Track=contact_metrics(fn,active&track,t,te,contact_threshold_N),
        pulses=pulse,actual_QP_and_progress_intervals=intervals(qual,t,te),actual_incoming_positive_QP_progress_intervals=intervals(incoming,t,te),
        actual_QP_and_progress_duration_s=float(qual.sum()*dt),actual_incoming_positive_QP_progress_duration_s=float(incoming.sum()*dt),
        actual_QP_progress_and_positive_task_contact_duration_s=float((qual&(fn>contact_threshold_N)).sum()*dt),
        actual_QP_peak_Nm=float(native_delta[active&track].max(initial=0.)),
        qualifying_TCP_tangent_range_m_s=[float(tcp_tangent[qual].min()),float(tcp_tangent[qual].max())] if qual.any() else None,
        qualifying_H_min_J=float(a['B_H'][qual].min()) if qual.any() else None,
        planar_surface_inward_nonzero_fraction=float(np.mean(surface<-1e-9)) if len(surface) else None,
        planar_surface_outward_nonzero_fraction=float(np.mean(surface>1e-9)) if len(surface) else None,
        planar_surface_tangent_nonzero_fraction=float(np.mean(abs(surface)<=1e-9)) if len(surface) else None,
        surface_direction_classification_tolerance_N=1e-9,
        surface_projection_range_N=[float(surface.min()),float(surface.max())] if len(surface) else None,
        virtual_hand_scope='bilateral projected Kelvin-Voigt; actual inward/outward surface projections are reported, not enforced unilaterally',
        continuous_TCP_progress_before_stop=dict(scope='actual world-XY circle tangent velocity while Track; contact is independently counted',
            native_samples=int(before.sum()),duration_s=float(before.sum()*dt),
            tangent_range_m_s=[float(before_v.min()),float(before_v.max())] if len(before_v) else None,
            tangent_mean_m_s=float(before_v.mean()) if len(before_v) else None,
            signed_tangent_travel_m=float(before_v.sum()*dt),
            positive_tangent_native_samples=int((before&(tcp_tangent>0)).sum()),
            above_20percent_nominal_native_samples=int((before&(tcp_tangent>.2*nominal_speed)).sum())),
        human_point_table_normal_motion_since_admission_m=dict(range=[float(normal_motion.min()),float(normal_motion.max())],
            scope='actual material-point movement includes nominal wiping; planar force does not prohibit coupled vertical robot motion'),
        signed_human_work_J=float(WH[-1]),positive_human_work_J=float(np.maximum(a['p_H'],0).sum()*dt),
        minimum_banks_J=[float(a['b_E'].min()),float(a['B_H'].min())],
        cumulative_native_human_work_at_H_guard_J=None if human is None else float(np.sum(a['p_H'][t<human['time_s']-1e-9])*dt),
        declared_summary=json.loads((source/'summary.json').read_text()),
        sources={name:sha(source/name) for name in ('physical_log.npz','ticks.json','events.json','inputs.json','config.json','initial.npz','summary.json')},
        scope='new actually applied short simulation, independently read at saved native nodes; H guard only if explicit actual event; no continuous/unknown-input/hardware guarantee')
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');return result


def plot(source,out,*,model_path,contact_threshold_N=.001):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from .stage9_evidence import force_references
    from .continuous_demo_diagnostics import COLORS
    source,out,model_path=map(Path,(source,out,model_path));config,ticks,events,inputs,a=load(source)
    g=native_geometry(model_path,a,config,inputs);n=g['normal'];t=a['t'];te=a['t_end'];tt=np.asarray([x['t_s'] for x in ticks])
    modes=np.asarray([x['mode'] for x in ticks]);native_modes=np.repeat(modes,4)
    raw=np.asarray([x['raw_theta_J'] for x in ticks]);R=np.asarray([x['reserves_J'] for x in ticks]);shape=np.asarray([x['theta_qp_J'] for x in ticks]);delta,_,_=actual_qp(ticks,a['tau_a'])
    fd,_,_=force_references(source,ticks,config);fn=a['task_force']@n;F=a['human_force'];ph=a['p_H'];force=np.linalg.norm(F,axis=1)
    phase=np.repeat(np.asarray([x.get('phase',np.nan) for x in ticks]),4);orientation=json.loads((source/'config.json').read_text()).get('circle',{}).get('orientation_rad',0.)
    tangent=np.c_[-np.sin(phase+orientation),np.cos(phase+orientation),np.zeros(len(t))];vt=np.einsum('ij,ij->i',g['TCP_velocity'],tangent)*1e3;vt[native_modes!='Track']=np.nan
    fig,axes=plt.subplots(7,1,figsize=(13,15),sharex=True,constrained_layout=True)
    axes[0].plot(t,fn,label='Actual native Fn',color='#20334b');axes[0].step(tt,fd,where='post',label='Active Fd',color='#d69922');axes[0].axhline(15,color='#a64b4b',ls=':',label='Unchanged15N cap')
    axes[0].axhline(contact_threshold_N,color='#7d8f99',ls=':',label=f'Contact predicate Fn>{contact_threshold_N:g}N')
    if config.get('Track_force_low_N') is not None:axes[0].axhline(float(config['Track_force_low_N']),color='#a64b4b',ls='--',label='Track lower bound')
    axes[0].set(ylabel='Task normal [N]')
    for j,c in enumerate(['#337bad','#cc7946','#7953a6']):axes[1].plot(t,F[:,j],color=c,label=f'Actual F{"xyz"[j]}')
    axes[1].plot(t,force,color='#20334b',ls='--',label='|F|');axes[1].plot(t,F@n,color='#b83e72',label='Actual F dot table normal');axes[1].set(ylabel='Human force [N]')
    axes[2].plot(t,ph*1e3,color='#b83e72',label='pH=-F dot vH (outgoing positive)');axes[2].axhline(0,color='#999999',lw=.8);axes[2].set(ylabel='Human power [mW]')
    axes[3].plot(te,np.cumsum(ph*.00025)*1e3,color='#b83e72',label='Signed cumulative WH');axes[3].plot(te,np.cumsum(np.maximum(ph,0)*.00025)*1e3,color='#d69922',ls='--',label='Gross positive outgoing work');axes[3].set(ylabel='Human work [mJ]')
    axes[4].plot(te,a['B_H']*1e3,color='#7953a6',label='Actual settled BH');axes[4].step(tt,R[:,1]*1e3,where='post',color='#8190a2',label='Common R_H');axes[4].step(tt,raw[:,1]*1e3,where='post',color='#db8726',label='RAW switch R_H+eta_H');axes[4].step(tt,shape[:,1]*1e3,where='post',color='#168b80',ls='--',label='Shaped QP (not guard)');axes[4].axhline(0,color='#a64b4b',label='Hard floor0');axes[4].axhline(float(config['H_cap_J'])*1e3,color='#7953a6',ls=':',label='H cap');axes[4].set(ylabel='H available [mJ]')
    axes[5].step(tt,delta,where='post',color='#b83e72',label='Applied post-limit QP deviation');axes[5].axhline(.01,color='#999999',ls=':',label='.01Nm qualifier');axes[5].set(ylabel='QP [Nm]')
    twin=axes[5].twinx();twin.plot(t,vt,color='#078e9d',alpha=.7,label='True TCP tangent (Track)');twin.set_ylabel('TCP tangent [mm/s]',color='#078e9d');twin.legend(loc='lower right',fontsize=8)
    axes[6].plot(te,a['b_E'],color='#227caa',label='Actual gravity-settled BE');axes[6].step(tt,raw[:,0],where='post',color='#db8726',label='RAW E switch');axes[6].axhline(0,color='#a64b4b');axes[6].set(ylabel='E available [J]',xlabel='Actual native simulation time [s]')
    starts=np.r_[0,np.flatnonzero(modes[1:]!=modes[:-1])+1];stops=np.r_[starts[1:],len(tt)]
    for lo,hi in zip(starts,stops):
        right=tt[hi] if hi<len(tt) else te[-1]
        for ax in axes:ax.axvspan(tt[lo],right,color=COLORS.get(modes[lo],'#dddddd'),alpha=.13,zorder=-10)
        axes[0].text((tt[lo]+right)/2,1.01,modes[lo],ha='center',va='bottom',fontsize=8,transform=axes[0].get_xaxis_transform())
    for ep in inputs:
        for ax in axes:ax.axvline(ep['time_s'],color='#b83e72',ls=':',alpha=.45)
    guards=guard_records(ticks,events)
    for hit in guards:
        for ax in axes:ax.axvline(hit['time_s'],color='#db8726',ls='--',alpha=.6)
        if hit['channel']=='H':axes[4].annotate(f"ACTUAL H guard {hit['time_s']:.3f}s\nBH {hit['bank_J']*1e3:.6f} <= raw {hit['raw_switch_J']*1e3:.6f}mJ",(hit['time_s'],hit['bank_J']*1e3),xytext=(12,20),textcoords='offset points',fontsize=8,arrowprops=dict(arrowstyle='->'))
    for ax in axes:ax.grid(alpha=.2);ax.legend(loc='best',fontsize=8,ncol=3)
    floor='OFF (no Track lower row)' if config.get('Track_force_low_N') is None else f"{config['Track_force_low_N']:g}N"
    fig.suptitle(f'Stage12 actual planar link4 trial | Track lower bound {floor}\nRaw native data, no smoothing; max |F dot table normal|={abs(F@n).max():.3g}N; H guard '+('observed' if any(x['channel']=='H' for x in guards) else 'NOT observed'))
    out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out,dpi=145);plt.close(fig)
    result=dict(plot=str(out.resolve()),bytes=out.stat().st_size,sha256=sha(out),source_physical_log_sha256=sha(source/'physical_log.npz'),
        actual_interval_s=[float(t[0]),float(te[-1])],contact_predicate=f'native Fn>{contact_threshold_N:g}N',table_normal_world=n.tolist(),actual_guards=guards,
        scope='actual saved native and control samples only; no smoothing, new simulation or fabricated boundary crossing')
    out.with_suffix('.json').write_text(json.dumps(result,indent=2)+'\n');return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('command',choices=('audit','plot'));p.add_argument('--results',required=True,type=Path);p.add_argument('--out',required=True,type=Path);p.add_argument('--model',required=True,type=Path);p.add_argument('--contact-threshold-N',type=float,default=.001);a=p.parse_args(argv)
    result=globals()[a.command](a.results,a.out,model_path=a.model,contact_threshold_N=a.contact_threshold_N)
    print(json.dumps({k:result.get(k) for k in ('passed','duration_s','H_guard_observed','actual_H_guard','minimum_banks_J','actual_max_abs_force_dot_table_normal_N','plot','bytes','sha256')}))


if __name__=='__main__':main()
