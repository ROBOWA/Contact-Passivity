"""Independent saved-log audit for constant-force, fully refilled KUKA rounds.

No simulation, controller evaluation or candidate acceptance occurs here.
Track errors use actual native force at aligned control timestamps.  Recover
targets are reconstructed only from the saved C2 force-ramp specification and
post-state target records; position-only approach has no active force target.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .continuous_demo_visuals import applied_qp_delta
from .stage8_capacity_sizing import analyse_arrays
from .dual_fast_step import force_lower_satisfied,force_lower_margin


def read(path, default=None):
    path=Path(path)
    return json.loads(path.read_text()) if path.is_file() else default


def field(record,*names,default=None):
    return next((record[k] for k in names if k in record and record[k] is not None),default)


def records(value,*keys):
    if isinstance(value,list):return value
    if isinstance(value,dict):
        return next((value[k] for k in keys if isinstance(value.get(k),list)),[])
    return []


def error_metrics(actual,desired,time):
    actual,desired,time=map(lambda x:np.asarray(x,float),(actual,desired,time))
    keep=np.isfinite(actual)&np.isfinite(desired)&np.isfinite(time)
    if not keep.any():return dict(samples=0,bias_N=None,MAE_N=None,RMS_N=None,peak_abs_N=None)
    actual,desired,time=actual[keep],desired[keep],time[keep]
    e=actual-desired;j=int(np.argmax(abs(e)))
    return dict(samples=len(e),first_s=float(time[0]),last_s=float(time[-1]),
        bias_N=float(e.mean()),MAE_N=float(abs(e).mean()),RMS_N=float(np.sqrt(np.mean(e*e))),
        peak_abs_N=float(abs(e[j])),peak_s=float(time[j]),peak_Fn_N=float(actual[j]),
        peak_Fd_N=float(desired[j]),Fn_range_N=[float(actual.min()),float(actual.max())],
        Fd_range_N=[float(desired.min()),float(desired.max())])


def force_references(root,ticks,config):
    """Current-tick reference, never an interpolated or held inactive goal.

    A scalar constant Track target is independent of phase.  The old recovery
    planner logs target after the fast step but labels the row by its start;
    reconstruct its known quintic algebraically, rather than compare that
    future target directly to an earlier native force sample.
    """
    tt=np.array([r['t_s'] for r in ticks],float)
    mode=np.array([r['mode'] for r in ticks])
    fd=np.full(len(tt),np.nan);phase=np.full(len(tt),'reference_free',dtype='<U32')
    fd[mode=='Track']=10.;phase[mode=='Track']='Track'
    provenance=[]
    for planpath in sorted(Path(root).glob('recovery_plan_*.json')):
        plan=read(planpath,{})
        rr=[r for r in plan.get('rows',[]) if r.get('status') in ('Connector','Track') and 'target_force_N' in r]
        if not rr:continue
        first=rr[0];start=float(first['t_s']);duration=float(plan.get('reference_config',{}).get('force_ramp_s',1.2))
        h=.001/duration;g=h**3*(10-15*h+6*h*h)
        initial=(float(first['target_force_N'])-10.*g)/(1.-g)
        def target(t):
            u=np.clip((np.asarray(t)-start)/duration,0.,1.)
            return initial+(10.-initial)*u**3*(10.-15.*u+6.*u*u)
        errors=[abs(float(r['target_force_N'])-float(target(float(r['t_s'])+.001))) for r in rr]
        valid=max(errors,default=float('inf'))<=1e-8
        stop=float(plan.get('rows',[])[-1]['t_s'])+.001
        select=(mode=='Recover')&(tt>=start-1e-9)&(tt<stop-1e-9)
        if valid:
            fd[select]=target(tt[select]);phase[select]=np.where(tt[select]<start+duration-1e-9,'Recover_force_ramp','Recover_capture')
        provenance.append(dict(path=str(planpath),start_s=start,duration_s=duration,
            inferred_start_N=initial,end_N=10.,start_derivatives_N_s_N_s2=[0.,0.],
            end_derivatives_N_s_N_s2=[0.,0.],post_target_reconstruction_max_error_N=max(errors),
            reconstructed=bool(valid),formula='F0+(10-F0)*(10u^3-15u^4+6u^5), u=clip((t-t0)/T,0,1)',
            scope='saved pure-reference algebra; no model/controller replay'))
    # New explicit current-target records take precedence over reconstruction.
    for i,row in enumerate(ticks):
        if row['mode']!='Recover':continue
        value=row.get('force_target_current_N')
        if value is not None and row.get('force_control_active') is True:
            fd[i]=float(value)
            if phase[i]=='reference_free':phase[i]='Recover_force_control'
    return fd,phase,provenance


def gate_checks(gates,inputs,ticks,actual_start_BH,*,cap_J=.008,dwell_s=.3,tolerance_J=1e-12):
    """Cross-check logged gate decisions against actual onset account samples."""
    tt=np.array([r['t_s'] for r in ticks]);out=[]
    for n,episode in enumerate(inputs):
        now=float(episode['time_s']);matches=[g for g in gates if g.get('name')==episode.get('name') and abs(float(g.get('time_s',-1))-now)<=1e-9]
        if not matches:
            out.append(dict(name=episode.get('name'),time_s=now,passed=False,checks=dict(actual_onset_gate_record=False)))
            continue
        g=matches[-1];j=int(np.argmin(abs(tt-now)))
        active=field(g,'contact_active','contact')
        bh=field(g,'B_H_J','B_H','BH')
        checks=dict(actual_onset_gate_record=True,actual_tick_time=bool(abs(tt[j]-now)<=1e-9),
            actual_Track=ticks[j]['mode']=='Track',independently_inactive=active is False,
            full_actual_H=abs(float(actual_start_BH[j])-cap_J)<=tolerance_J,
            full_logged_H=bh is not None and abs(float(bh)-cap_J)<=tolerance_J,
            continuous_dwell=float(g.get('no_contact_duration_s',-1.))>=dwell_s-1e-9,
            previous_input_ended=n==0 or now>float(inputs[n-1]['end_s'])+dwell_s-1e-9,
            captured_ready=g.get('capture_ready',g.get('track_ready',False)) is True,
            pair_continuation=g.get('continuation_verified') is True,
            gate_passed=g.get('actual_gate_pass',g.get('passed',False)) is True)
        if 'installed_s' in g:
            checks.update(input_installed_before_onset=float(g['installed_s'])<now-1e-10,
                actual_onset_continuation=g.get('actual_continuation_verified') is True,
                actual_onset_checked=abs(float(g.get('actual_onset_checked_s',-1))-now)<=1e-9,
                actual_onset_BH=abs(float(g.get('actual_B_H_J',-1))-float(actual_start_BH[j]))<=tolerance_J,
                preactivation_contact_record=isinstance(g.get('contact'),dict) and g['contact'].get('contact_active') is False,
                preactivation_contact_at_install=isinstance(g.get('contact'),dict) and abs(float(g['contact'].get('time_s',-1))-float(g['installed_s']))<=1e-9)
        out.append(dict(name=episode.get('name'),time_s=now,passed=all(checks.values()),checks=checks,
            actual_B_H_J=float(actual_start_BH[j]),record=g))
    return out


def physical_checks(arrays,modes,previous,*,Track_force_low_N=6.,tool_speed_m_s=.2):
    """One FK/Jacobian pass over EVERY native pose; no force/dynamics replay."""
    import mujoco
    from time import perf_counter
    from .dual_fast_step import FastLimits,tool_speed_margin,tool_speed_satisfied
    from .scene import load_model,ArmIndex,TimingConfig
    from .stage8_circle import tool_footprint_margin
    started=perf_counter();model=load_model();data=mujoco.MjData(model);arm=ArmIndex.from_model(model)
    limits=FastLimits(tool_speed_m_s=tool_speed_m_s);timing=TimingConfig();n=len(arrays['t']);tcp=model.site('tcp').id
    J=np.zeros((3,model.nv));workspace=float('inf');speed=0.;edge=float('inf');edge_index=None
    nominal_xy=[];nominal_speed=[]
    for i,(q,qd) in enumerate(zip(arrays['q'],arrays['qvel'])):
        data.qpos[arm.qpos_adr]=q;data.qvel[arm.dof_adr]=qd
        mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        mujoco.mj_jacSite(model,data,J,None,tcp)
        x=data.site_xpos[tcp];v=J@data.qvel
        workspace=min(workspace,float(np.minimum(x-np.asarray(limits.tool_low_m),np.asarray(limits.tool_high_m)-x).min()))
        speed=max(speed,float(np.linalg.norm(v)))
        this_edge=float(tool_footprint_margin(model,data).min())
        if this_edge<edge:edge=this_edge;edge_index=i
        if modes[i]=='Track':nominal_xy.append(x[:2].copy());nominal_speed.append(float(np.linalg.norm(v[:2])))
    slew=np.asarray(limits.slew_Nm_s)
    fast_tau=arrays['tau_a'][::timing.control_interval]
    changes=np.diff(np.vstack([previous,fast_tau]),axis=0)/timing.control_period
    qlo=model.jnt_range[arm.joint_ids,0]+limits.joint_margin_rad;qhi=model.jnt_range[arm.joint_ids,1]-limits.joint_margin_rad
    qmargin=float(np.minimum(arrays['q']-qlo,qhi-arrays['q']).min())
    qdmargin=float(limits.joint_speed_rad_s-abs(arrays['qvel']).max())
    taumargin=float((arm.torque_limit-abs(arrays['tau_a'])).min())
    slewmargin=float((slew-abs(changes)).min());fn=arrays['task_force'][:,2];track=modes=='Track'
    metrics=dict(native_samples=n,Fn_range_N=[float(fn.min()),float(fn.max())],
        force_upper_margin_N=float(limits.force_high_N-fn.max()),
        Track_force_lower_margin_N=force_lower_margin(fn[track],Track_force_low_N),
        Track_force_lower_bound_N=Track_force_low_N,
        Track_force_lower_bound_enabled=Track_force_low_N is not None,
        joint_position_min_margin_rad=qmargin,joint_speed_peak_rad_s=float(abs(arrays['qvel']).max()),joint_speed_min_margin_rad_s=qdmargin,
        torque_peak_utilization=float((abs(arrays['tau_a'])/arm.torque_limit).max()),torque_min_margin_Nm=taumargin,
        slew_peak_Nm_s=float(abs(changes).max()),slew_peak_utilization=float((abs(changes)/slew).max()),slew_min_margin_Nm_s=slewmargin,
        tool_workspace_min_margin_m=workspace,tool_speed_peak_m_s=speed,tool_speed_margin_m_s=tool_speed_margin(speed,limits.tool_speed_m_s),
        tool_speed_acceptance_limit_m_s=limits.tool_speed_m_s,tool_speed_acceptance_enabled=limits.tool_speed_m_s is not None,
        whole_tool_footprint_min_margin_m=edge,footprint_limiting_native_index=edge_index,
        footprint_limiting_time_s=float(arrays['t'][edge_index]) if edge_index is not None else None,
        actual_Track_XY_spans_m=np.ptp(np.asarray(nominal_xy),axis=0).tolist() if nominal_xy else None,
        actual_Track_tangent_speed_mean_m_s=float(np.mean(nominal_speed)) if nominal_speed else None,
        unexpected_native_contact_samples=int(np.count_nonzero(arrays['n_unexpected'])),wall_seconds=perf_counter()-started,
        scope='All saved native pre-integration q/qd, FK/Jacobian only; exact collision and visual-mesh support against oriented finite table edges; no dynamics/contact recalculation or intersample guarantee')
    checks=dict(native_joint_positions=qmargin>=-limits.geometry_tolerance,native_joint_velocities=qdmargin>=-limits.geometry_tolerance,
        actual_actuator_torque=taumargin>=-limits.torque_tolerance_Nm,
        actual_actuator_slew=slewmargin>=-limits.torque_tolerance_Nm/timing.control_period,
        actual_torque_held_over_native_substeps=bool(np.array_equal(arrays['tau_a'],np.repeat(fast_tau,timing.control_interval,axis=0))),
        native_tool_workspace=workspace>=-limits.geometry_tolerance,native_tool_speed=tool_speed_satisfied(speed,limits.tool_speed_m_s,tolerance=limits.geometry_tolerance),
        native_whole_tool_footprint=edge>=0.,no_unexpected_contacts=metrics['unexpected_native_contact_samples']==0)
    return dict(metrics=metrics,checks=checks,passed=all(checks.values()))


def source_provenance(run):
    invocation=read(run.with_name(run.name+'_invocation.json'),{})
    directory=Path(invocation.get('executed_sources',run.with_name(run.name+'_sources')))
    hashes=invocation.get('source_sha256',{});missing=[];bad=[]
    for name,digest in hashes.items():
        source=directory/name
        if not source.is_file():missing.append(name)
        elif hashlib.sha256(source.read_bytes()).hexdigest()!=digest:bad.append(name)
    return dict(recorded_source_head=field(invocation,'source_head','code_head'),source_directory=str(directory),
        declared_source_count=len(hashes),missing=missing,mismatched=bad,
        frozen_copies_match=bool(hashes) and not missing and not bad,
        scope='Executed frozen copy integrity, not equality to the later evidence-reader source')


def applied_input_windows(root,inputs,ticks,start,end,gates):
    """Inventory independently known active windows, including zero-force onset.

    Named input records are actually installed rounds. Entry programs identify
    additional inputs in the actual certified fixed-Yield suffix. A future
    program window counts only when its onset was reached while that saved
    entry's contiguous actual Yield mode remained applied; merely forecast
    future episodes past the observed mode/horizon are not executed coverage.
    """
    tt=np.array([r['t_s'] for r in ticks],float);modes=np.array([r['mode'] for r in ticks])
    windows=[]
    def add(onset,stop,source,body='link5',local=(0.,.04,.12),name=None):
        onset,stop=float(onset),float(stop)
        if onset<start-1e-9 or onset>=end-1e-9:return
        match=next((w for w in windows if abs(w['onset_s']-onset)<=1e-9 and
            abs(w['end_s']-stop)<=1e-9 and w['body']==body and np.array_equal(w['local_m'],local)),None)
        if match is None:
            match=dict(onset_s=onset,end_s=stop,body=body,local_m=list(local),name=name,sources=[])
            windows.append(match)
        match['sources'].append(source)
    for episode in inputs:
        add(episode['time_s'],episode['end_s'],'inputs.json',episode.get('body','link5'),
            episode.get('local',(0.,.04,.12)),episode.get('name'))
    for path in sorted(Path(root).glob('entry_*.json')):
        entry=read(path,{})
        program=entry.get('actual_program',{});mode=path.stem.removeprefix('entry_')
        if mode not in ('Yield','TerminalYield') or not len(tt):continue
        entered=float(entry.get('time_s',entry.get('entry_time_s',-1.)))
        candidates=np.flatnonzero((tt>=entered-1e-9)&(modes==mode))
        if not len(candidates):continue
        first=int(candidates[0]);last=first
        while last<len(tt) and modes[last]==mode:last+=1
        observed_end=float(tt[last]) if last<len(tt) else float(end)
        for episode in program.get('episodes',[]):
            onset=float(episode['start']);stop=onset+2*float(episode['ramp'])+float(episode['hold'])
            if entered-1e-9<=onset<observed_end-1e-9:
                add(onset,stop,path.name,program.get('body',episode.get('body','link5')),
                    program.get('local',episode.get('local',(0.,.04,.12))))
    for window in windows:
        episode=next((r for r in inputs if abs(float(r['time_s'])-window['onset_s'])<=1e-9 and
            abs(float(r['end_s'])-window['end_s'])<=1e-9),None)
        gate=next((g for g in gates if abs(float(g['time_s'])-window['onset_s'])<=1e-9 and g.get('passed') is True),None)
        window['matched_named_round']=episode.get('name') if episode else None
        window['actual_full_Track_gate_verified']=episode is not None and gate is not None
        window['activity_basis']='independently known scheduled active branch, including zero-force ramp start; not inferred from force or power'
    windows.sort(key=lambda r:r['onset_s'])
    return dict(passed=bool(windows) and all(w['actual_full_Track_gate_verified'] for w in windows),
        actual_known_window_count=len(windows),named_round_count=len(inputs),windows=windows,
        ungated_windows=[w for w in windows if not w['actual_full_Track_gate_verified']],
        scope='Executed onsets only; saved future windows not reached in their applied entry-mode interval are excluded')


def run_completion(root,summary):
    """A passing observed prefix or missing summary is never a complete run."""
    root=Path(root);markers=sorted(str(p) for p in root.glob('ABORTED_DIAGNOSTIC*'))
    exists=(root/'summary.json').is_file()
    return dict(passed=exists and summary.get('complete_continuous_pass') is True and not markers,
        summary_file_exists=exists,complete_continuous_pass=summary.get('complete_continuous_pass') is True,
        aborted_diagnostic_markers=markers)


def raw_primary_input_coverage(times,human_force,inputs,gates):
    """Actual force must be exactly zero outside the fully gated primary rounds.

    The separate program-window inventory still checks zero-force active
    branch onsets; this physical-channel test cannot replace that activity
    check. The 1ns allowance only aligns recorded clocks, not force magnitude.
    """
    times=np.asarray(times,float);human_force=np.asarray(human_force,float)
    if human_force.shape!=(len(times),3):raise ValueError('native three-vector human force required')
    covered=np.zeros(len(times),bool);accepted=[]
    for episode in inputs:
        valid=any(g.get('passed') is True and abs(float(g['time_s'])-float(episode['time_s']))<=1e-9 for g in gates)
        if not valid:continue
        covered|=(times>=float(episode['time_s'])-1e-9)&(times<=float(episode['end_s'])+1e-9)
        accepted.append(episode.get('name'))
    unexpected=np.flatnonzero((~covered)&np.any(human_force!=0.,axis=1))
    finite=bool(np.isfinite(human_force).all())
    return dict(passed=finite and not len(unexpected),human_force_finite=finite,
        gated_primary_rounds=accepted,uncovered_nonzero_native_samples=len(unexpected),
        first_uncovered_force=None if not len(unexpected) else dict(time_s=float(times[unexpected[0]]),
            force_N=human_force[unexpected[0]].tolist()),
        scope='raw applied human_force exactly zero outside actual fully gated inputs.json primary windows; inclusive boundaries with 1ns clock tolerance, no force threshold')


def audit(run):
    run=Path(run);doc=read(run/'config.json',{});cfg=doc.get('config',{});summary=read(run/'summary.json',{})
    ticks=read(run/'ticks.json',[]);inputs=read(run/'inputs.json',[]);transfers=read(run/'transfers.json',[])
    gates=records(read(run/'rounds.json',[]),'rounds','onsets','gates','events')
    with np.load(run/'physical_log.npz',allow_pickle=False) as z:a={k:z[k].copy() for k in z.files}
    if not ticks or len(a['t'])!=4*len(ticks):raise ValueError('complete aligned native/control records required')
    tt=np.array([r['t_s'] for r in ticks]);aligned=bool(np.max(abs(a['t'][::4]-tt))<=1e-9)
    if not aligned:raise ValueError('native/control timestamps do not align')
    modes=np.array([r['mode'] for r in ticks]);native_modes=np.repeat(modes,4)
    cap=float(cfg.get('H_cap_J',.008));target=float(cfg.get('B_target_J',.008));dwell=float(cfg.get('no_contact_dwell_s',.3))
    Ecap=float(cfg.get('b_E_cap_J',8.));initial_E=float(cfg.get('b_E0_J',3.));initial_H=float(cfg.get('B_H0_J',.008))
    profile=analyse_arrays(a,available_capacity_J=Ecap,transfers=transfers,initial_available_J=initial_E,
        initial_human_J=initial_H,human_capacity_J=cap,native_step_s=.00025)
    ni=profile['nodes']['native_index'];sel=ni>=0;index=ni[sel]
    eerr=float(np.max(abs(profile['E']['balance'][1:][sel]-a['b_E'][index])))
    herr=float(np.max(abs(profile['H']['balance'][1:][sel]-a['B_H'][index])))
    gates_result=gate_checks(gates,inputs,ticks,a['B_H_start'][::4],cap_J=cap,dwell_s=dwell)
    for result in gates_result:
        record=result.get('record',{});installed=record.get('installed_s')
        if installed is None:continue
        quiet=(a['t']>=float(installed)-1e-9)&(a['t']<result['time_s']-1e-9)
        checks=result['checks']
        checks['actual_installed_prefix_nonempty']=bool(quiet.any())
        checks['no_force_before_actual_onset']=bool(quiet.any() and np.all(a['human_force'][quiet]==0.))
        checks['human_bank_flat_before_onset']=bool(quiet.any() and np.all(abs(a['B_H'][quiet]-cap)<=1e-12))
        result['installed_prefix_native_samples']=int(quiet.sum())
        result['passed']=all(checks.values())
    input_windows=applied_input_windows(run,inputs,ticks,float(a['t'][0]),float(a['t_end'][-1]),gates_result)
    complete=run_completion(run,summary)
    input_coverage=raw_primary_input_coverage(a['t'],a['human_force'],inputs,gates_result)
    fd,force_phase,reference_provenance=force_references(run,ticks,cfg)
    fn=a['task_force'][::4,2];raw=np.array([r.get('raw_theta_J',[np.nan,np.nan]) for r in ticks],float)
    bh=a['B_H_start'][::4];be=a['E_c_start'][::4]-float(np.median(a['E_c']-a['b_E']))
    delta=np.array([applied_qp_delta(r) for r in ticks]);eps=float(cfg.get('intervention_epsilon_Nm',.01))
    first=float(inputs[0]['time_s']) if inputs else float(tt[-1]+.001)
    nominal=(modes=='Track')&(tt<first-1e-9)
    episodes=[]
    for n,episode in enumerate(inputs):
        select=(tt>=episode['time_s']-1e-9)&(tt<episode['end_s']-1e-9)&(modes=='Track')
        meaningful=select&(delta>eps)
        ample=meaningful&(bh>=.25*cap)&((bh-raw[:,1])>=.0001)
        next_onset=float(inputs[n+1]['time_s']) if n+1<len(inputs) else float(tt[-1]+.001)
        restored=(tt>episode['end_s']+1e-9)&(tt<=next_onset+1e-9)&(abs(bh-cap)<=1e-12)
        first_full=np.flatnonzero(restored)
        full_time=float(tt[first_full[0]]) if len(first_full) else None
        full_source='actual_native_start' if len(first_full) else None
        # A conserved paid bookkeeping jump can be the final event.  It has
        # no associated new physical sample; do not fabricate one or discard
        # its legitimately settled balances.
        boundaries=[p for p in transfers if episode['end_s']+1e-9<float(p['time_s'])<=next_onset+1e-9 and
            abs(float(p.get('after_J',[np.nan,np.nan])[1])-cap)<=1e-12]
        if boundaries:
            boundary=min(boundaries,key=lambda p:p['time_s'])
            if full_time is None or boundary['time_s']<full_time:
                full_time=float(boundary['time_s']);full_source='conserved_paid_bookkeeping_boundary'
        intervals=[];ii=np.flatnonzero(meaningful)
        for group in np.split(ii,np.flatnonzero(np.diff(ii)>1)+1):
            if len(group):intervals.append([float(tt[group[0]]),float(tt[group[-1]]+.001)])
        episodes.append(dict(name=episode['name'],onset_s=episode['time_s'],end_s=episode['end_s'],
            Track_error=error_metrics(fn[select],fd[select],tt[select]),
            actual_meaningful_correction_steps=int(meaningful.sum()),actual_meaningful_correction_s=float(meaningful.sum()*.001),
            ample_budget_correction_steps=int(ample.sum()),ample_budget_correction_s=float(ample.sum()*.001),
            ample_budget_display_criterion=dict(B_H_at_least_fraction_of_cap=.25,H_raw_margin_at_least_J=.0001),
            correction_epsilon_Nm=eps,correction_intervals_s=intervals,
            correction_peak_Nm=float(np.max(delta[select],initial=0.)),
            B_H_during_correction_min_J=float(bh[meaningful].min()) if meaningful.any() else None,
            H_raw_margin_during_correction_min_J=float((bh-raw[:,1])[meaningful].min()) if meaningful.any() else None,
            E_raw_margin_during_correction_min_J=float((be-raw[:,0])[meaningful].min()) if meaningful.any() else None,
            full_after_end_s=full_time,full_after_end_source=full_source,
            modes=sorted(set(modes[(tt>=episode['time_s']-1e-9)&(tt<episode['end_s']-1e-9)]))))
    transfer_checks=[]
    for payment in transfers:
        now=float(payment['time_s']);delta_J=float(payment['delta_J']);j=int(np.argmin(abs(tt-now)))
        before=np.array(payment.get('before_J',[np.nan,np.nan]),float);after=np.array(payment.get('after_J',[np.nan,np.nan]),float)
        current_sample=bool(abs(tt[j]-now)<=1e-9 and abs(bh[j]-after[1])<=1e-10)
        terminal_boundary=bool(abs(now-float(a['t_end'][-1]))<=1e-9 and
            abs(float(summary.get('end_time_s',-1))-now)<=1e-9 and
            np.max(abs(before-np.array([a['b_E'][-1],a['B_H'][-1]])))<=1e-10 and
            np.max(abs(after-np.array([profile['E']['balance'][-1],profile['H']['balance'][-1]])))<=1e-10 and
            np.max(abs(after-np.asarray(summary.get('final_balances_J',[np.nan,np.nan]))))<=1e-10)
        check=dict(allowed_mode=payment.get('mode') in ('Track','Yield'),inactive=payment.get('contact_active') is False,
            dwell=float(payment.get('no_contact_duration_s',-1))>=dwell-1e-9,
            pair_continuation=payment.get('continuation_verified') is True,
            positive_bounded_payment=0.<delta_J<=float(cfg.get('transfer_rate_J_s',.003))*.01+1e-12,
            conserved_jump=bool(np.max(abs((after-before)-np.array([-delta_J,delta_J])))<=1e-12),
            post_payment_H_cap=bool(after[1]<=cap+1e-12),both_post_payment_floors=bool(np.all(after>=0)),
            actual_current_post_H=current_sample or terminal_boundary,
            payment_not_after_physical_end=now<=float(a['t_end'][-1])+1e-9)
        transfer_checks.append(dict(time_s=now,passed=all(check.values()),checks=check,
            actual_post_balance_source='native_start' if current_sample else 'independently_reconstructed_final_bookkeeping_jump' if terminal_boundary else 'unverified'))
    yi=np.isin(native_modes,['Yield','TerminalYield']);track=native_modes=='Track'
    events=read(run/'events.json',[]);latches=[e for e in events if e.get('kind')=='controller_guard_terminal_latch']
    latch=float(latches[0]['time']) if latches else summary.get('latch_time_s')
    with np.load(run/'initial.npz',allow_pickle=False) as initial:
        initial_previous=initial['previous'].copy()
        actual_admission=dict(actual_E_c_J=float(initial['energy']),actual_B_H_J=float(initial['B_H']))
    physical=physical_checks(a,native_modes,initial_previous,Track_force_low_N=cfg.get('Track_force_low_N',6.),
        tool_speed_m_s=cfg.get('tool_speed_m_s',.2))
    sources=source_provenance(run)
    checks=dict(exact_200mm_config=doc.get('circle',{}).get('radius_m')==.1 and doc.get('circle',{}).get('period_s')==30.,
        constant_force_config=doc.get('circle',{}).get('force_amplitude_N')==0.,
        initial_banks_and_cap=initial_E==3. and initial_H==.008 and cap==.008 and target==.008,
        actual_initial_banks=actual_admission['actual_E_c_J']==4. and actual_admission['actual_B_H_J']==.008,
        executed_source_copies_match=sources['frozen_copies_match'],
        exact_constant_Track_reference=bool(np.all(abs(np.array([field(r,'force_target_current_N','force_target_N',default=np.nan) for r in ticks if r['mode']=='Track'],float)-10.)<=1e-10)),
        actual_tick_native_alignment=aligned,both_hard_zero_floors=bool(profile['E']['balance'].min()>=0 and profile['H']['balance'].min()>=0),
        physical_upper_caps=bool(np.max(profile['E']['balance'])<=Ecap+1e-10 and np.max(profile['H']['balance'])<=cap+1e-12),
        independent_E_reconstruction=eerr<=1e-10,independent_H_reconstruction=herr<=1e-10,
        ledger_closure=float(np.max(abs(a['ledger_error'])))<=1e-10,
        all_actual_rounds_full_dwelled_captured_certified=bool(inputs) and all(g['passed'] for g in gates_result),
        all_applied_known_input_onsets_gated=input_windows['passed'],
        recorded_complete_continuous_run=complete['passed'],
        raw_human_force_zero_outside_gated_primary_windows=input_coverage['passed'],
        at_least_two_rounds=len(inputs)>=2,
        no_recorded_runner_failure=summary.get('first_failure') is None,
        each_round_restored_before_next=bool(episodes) and all(e['full_after_end_s'] is not None for e in episodes),
        visible_QP_with_meaningful_budget=any(e['ample_budget_correction_steps']>=100 for e in episodes),
        all_payments_admissible=bool(transfers) and all(p['passed'] for p in transfer_checks),
        paid_jump_conservation=profile['transfer_jump_conservation'],
        slow_rate_payments=all(b['time_s']-a0['time_s']>=.01-1e-9 for a0,b in zip(transfers,transfers[1:])),
        physical_force_cap=bool(np.max(a['task_force'][:,2])<=15.+1e-7),
        Track_force_floor=force_lower_satisfied(a['task_force'][track,2],cfg.get('Track_force_low_N',6.)),
        no_unverified_dissipation_credit=not np.any(a['c_T']) and not np.any(a['c_R']),
        human_power_identity=float(np.max(abs(a['power_identity_error'])))<=1e-10,
        observed_Yield_power=not yi.any() or float(np.max(a['p_H'][yi]))<=1e-7,
        recovery_reference_reconstruction=all(r['reconstructed'] for r in reference_provenance),
        no_post_latch_transfer=latch is None or not any(p['time_s']>=latch-1e-9 for p in transfers),
        no_post_latch_restart=latch is None or all(r['mode'] in ('Brake','TerminalYield') for r in ticks if r['t_s']>=latch-1e-9))
    checks.update(physical['checks'])
    force_metrics={name:error_metrics(fn[force_phase==name],fd[force_phase==name],tt[force_phase==name])
        for name in sorted(set(force_phase)) if name!='reference_free'}
    recovered_entries=np.flatnonzero((modes[1:]=='Track')&(modes[:-1]=='Recover'))+1
    for n,j in enumerate(recovered_entries):
        following=np.flatnonzero(modes[j:]!='Track');end=j+int(following[0]) if len(following) else len(tt)
        force_metrics[f'post_Recover_Track_{n}']=error_metrics(fn[j:end],fd[j:end],tt[j:end])
    global_peak=int(np.argmax(a['task_force'][:,2]));global_goal=fd[global_peak//4]
    hashes={name:dict(bytes=(run/name).stat().st_size,sha256=hashlib.sha256((run/name).read_bytes()).hexdigest())
        for name in ('physical_log.npz','ticks.json','events.json','config.json','inputs.json','transfers.json','rounds.json') if (run/name).is_file()}
    return dict(schema='stage9-constant-force-independent-rounds-evidence-v1',run=str(run.resolve()),
        passed=all(checks.values()),checks=checks,source_files=hashes,
        reader_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        physical=physical,source_provenance=sources,actual_admission=actual_admission,
        actual_interval_s=[float(a['t'][0]),float(a['t_end'][-1])],duration_s=float(a['t_end'][-1]-a['t'][0]),
        wall_seconds=summary.get('wall_seconds'),native_rows=len(a['t']),fast_ticks=len(ticks),
        nominal_Track_force=error_metrics(fn[nominal],fd[nominal],tt[nominal]),force_tracking_by_phase=force_metrics,
        force_error_scope='Fn-Fd at exactly aligned actual native first sample of each 1ms control tick; no smoothing/interpolation; position-only approach and Brake/Yield have no active force tracking error',
        force_reference_provenance=reference_provenance,rounds=gates_result,episodes=episodes,
        applied_known_input_windows=input_windows,
        recorded_completion=complete,raw_primary_input_coverage=input_coverage,
        transfers=transfer_checks,paid_transfer_count=len(transfers),paid_transfer_J=sum(p['delta_J'] for p in transfers),
        independent_E_reconstruction_max_error_J=eerr,independent_H_reconstruction_max_error_J=herr,
        minimum_banks_J=[float(profile['E']['balance'].min()),float(profile['H']['balance'].min())],
        final_banks_J=[float(profile['E']['balance'][-1]),float(profile['H']['balance'][-1])],
        last_native_post_banks_J=[float(a['b_E'][-1]),float(a['B_H'][-1])],
        final_balance_scope='independently reconstructed chronological work/caps/paid jumps, including a final bookkeeping-only jump when logged; never a fabricated physical sample',
        controller_spill_J=float(a['spill_E_J'].sum()),human_spill_J=float(a['spill_H_J'].sum()),
        signed_actuator_work_J=float(a['P_a'].sum()*.00025),signed_human_work_J=float(a['p_H'].sum()*.00025),
        max_ledger_closure_J=float(abs(a['ledger_error']).max()),
        Yield_max_positive_pH_W=float(max(0.,a['p_H'][yi].max())) if yi.any() else None,
        Yield_positive_work_J=float(np.maximum(a['p_H'][yi],0.).sum()*.00025),
        global_force_peak=dict(time_s=float(a['t'][global_peak]),Fn_N=float(a['task_force'][global_peak,2]),
            mode=str(native_modes[global_peak]),Fd_N=float(global_goal) if np.isfinite(global_goal) else None),
        events=[e for e in events if e.get('kind') in ('human_guard_brake','controller_guard_terminal_latch','begin_recover','recover_complete','terminal_funding_failure')],
        terminal_latch_s=latch,summary_passed=summary.get('passed'),summary_first_failure=summary.get('first_failure'),
        scope='Finite deterministic saved-data evidence. Logged continuation admission is cross-checked against actual accounts; no new policy proof, continuous guarantee, hardware or realtime claim.')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args(argv);result=audit(a.results)
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(passed=result['passed'],checks=result['checks'],nominal_Track_force=result['nominal_Track_force'],out=str(a.out))))
    return 0 if result['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
