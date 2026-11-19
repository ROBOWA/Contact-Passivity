"""Saved native evidence for opt-in conservative-gravity settlement.

No dynamics are integrated here. ``shadow`` reaccounts an existing physical
trace; it cannot establish admission, QP feasibility or a new closed-loop run.
Native work and signed conservative potential changes are settled together,
then upper spill is applied. Lower balances are never clipped.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()


def reaccount(work_a_J,delta_U_g_J,*,initial_J=3.,cap_J=8.,credits_J=None,
              paid_at_start_J=None):
    """Independent scalar chronological residual-work settlement, no floor clip."""
    wa,du=np.asarray(work_a_J,float),np.asarray(delta_U_g_J,float)
    if wa.ndim!=1 or wa.shape!=du.shape:raise ValueError('aligned one-dimensional work/potential increments required')
    credit=np.zeros_like(wa) if credits_J is None else np.asarray(credits_J,float)
    paid=np.zeros_like(wa) if paid_at_start_J is None else np.asarray(paid_at_start_J,float)
    if credit.shape!=wa.shape or paid.shape!=wa.shape:raise ValueError('unaligned credit/payment increments')
    if not all(np.isfinite(x).all() for x in (wa,du,credit,paid)):raise ValueError('finite increments required')
    if np.any(credit<0) or np.any(paid<0):raise ValueError('nonnegative certified credit/payment increments required')
    if not np.isfinite(initial_J) or initial_J<0 or cap_J is not None and (not np.isfinite(cap_J) or cap_J<initial_J):
        raise ValueError('valid declared initial available bank and cap required')
    start=np.empty_like(wa);end=np.empty_like(wa);spill=np.empty_like(wa);bank=float(initial_J)
    for i in range(len(wa)):
        bank-=float(paid[i]);start[i]=bank
        raw=bank-float(wa[i])+float(du[i])+float(credit[i])
        spill[i]=max(0.,raw-cap_J) if cap_J is not None else 0.
        bank=raw-spill[i];end[i]=bank
    expected=float(initial_J)-np.cumsum(wa)+np.cumsum(du)+np.cumsum(credit)-np.cumsum(paid)-np.cumsum(spill)
    return dict(bank_start_J=start,bank_end_J=end,spill_J=spill,
        residual_work_J=wa-du,closure_error_J=end-expected,
        floor_violated=bool(np.any(start<0) or np.any(end<0)))


def _stat(x):
    x=np.asarray(x,float)
    return dict(min=float(x.min()),max=float(x.max()),mean=float(x.mean()),RMS=float(np.sqrt(np.mean(x*x))))


def shadow(source,out,*,seconds=30.,initial_J=3.,cap_J=8.):
    """Exact same Stage10 trace, virtual new-account diagnostic only."""
    source,out=Path(source),Path(out);out.mkdir(parents=True,exist_ok=False)
    doc=json.loads((source/'config.json').read_text());config=doc['config']
    with np.load(source/'physical_log.npz',allow_pickle=False) as raw:
        all_t=raw['t'];all_te=raw['t_end'];begin=float(all_t[0]);stop=begin+seconds
        ids=np.flatnonzero((all_t>=begin-1e-9)&(all_te<=stop+1e-9))
        if not len(ids) or np.max(np.diff(ids),initial=1)!=1:raise ValueError('contiguous native interval required')
        if ids[-1]+1>=len(all_t):raise ValueError('shadow requires archived next-state potential; do not infer final endpoint')
        t=all_t[ids].copy();te=all_te[ids].copy()
        if np.max(abs(all_t[ids+1]-te))>1e-9:raise ValueError('potential endpoints do not match native t_end')
        keys=('P_a','p_H','U_g_start','b_E','spill_E_J','c_T','c_R','B_H','ledger_error')
        a={key:raw[key][ids].copy() for key in keys}
        ug_end=raw['U_g_start'][ids+1].copy()
    dt=.00025
    if np.max(abs(te-t-dt))>1e-9:raise ValueError('expected archived native .25ms grid')
    transfers=json.loads((source/'transfers.json').read_text());paid=np.zeros(len(t))
    selected_payments=[]
    for payment in transfers:
        at=float(payment['time_s'])
        if t[0]-1e-9<=at<te[-1]-1e-9:
            i=int(np.argmin(abs(t-at)))
            if abs(t[i]-at)>1e-9:raise ValueError('payment not at a native start')
            paid[i]+=float(payment['delta_J']);selected_payments.append(payment)
    wa=a['P_a']*dt;du=ug_end-a['U_g_start'];credit=(a['c_T']+a['c_R'])*dt
    new=reaccount(wa,du,initial_J=initial_J,cap_J=cap_J,credits_J=credit,paid_at_start_J=paid)
    # Both cap histories must be retained when comparing old and new coordinates.
    mapped=a['b_E']+np.cumsum(a['spill_E_J'])+(ug_end-a['U_g_start'][0])-np.cumsum(new['spill_J'])
    residual=new['residual_work_J']/dt
    report=dict(schema='stage11-archived-native-gravity-shadow-v1',
        scope='DIAGNOSTIC SHADOW on unchanged accepted Stage10 physical trace; not a new controlled trajectory or reserve certificate',
        source=str(source.resolve()),source_sha256={name:sha(source/name) for name in ('physical_log.npz','config.json','transfers.json')},
        interval_s=[float(t[0]),float(te[-1])],native_step_s=dt,native_samples=len(t),
        controller_accounting='gravity_settled_shadow',initial_available_J=initial_J,upper_cap_J=cap_J,
        old_available_start_peak_min_end_J=[float(config['b_E0_J']),float(a['b_E'].max()),float(a['b_E'].min()),float(a['b_E'][-1])],
        new_available_start_peak_min_end_J=[initial_J,float(max(initial_J,new['bank_end_J'].max())),float(min(initial_J,new['bank_end_J'].min())),float(new['bank_end_J'][-1])],
        actual_actuator_work_J=float(wa.sum()),gross_actuator_positive_work_J=float(np.maximum(wa,0).sum()),
        gross_actuator_returned_work_J=float(-np.minimum(wa,0).sum()),
        conservative_delta_Ug_J=float(du.sum()),conservative_potential_peak_to_peak_J=float(np.ptp(np.r_[a['U_g_start'][0],ug_end])),
        residual_work_J=float(new['residual_work_J'].sum()),old_upper_spill_J=float(a['spill_E_J'].sum()),
        new_upper_spill_J=float(new['spill_J'].sum()),paid_J=float(paid.sum()),human_work_J=float(a['p_H'].sum()*dt),
        certified_dissipation_credit_J=float(credit.sum()),P_actual_W=_stat(a['P_a']),
        conservative_difference_rate_W=_stat(du/dt),P_residual_same_native_interval_W=_stat(residual),
        new_max_closure_error_J=float(abs(new['closure_error_J']).max()),
        mapped_old_coordinate_max_error_J=float(abs(mapped-new['bank_end_J']).max()),
        BH_range_J=[float(a['B_H'].min()),float(a['B_H'].max())],floor_violated=new['floor_violated'],
        equation='B_E^+=B_E^- - W_a + (U_g(q_end)-U_g(q_start)) + verified_credits - paid_Delta - upper_spill',
        storage_identity='K+U_g+E_old = K+E_new+U_g(q0) before cap-history differences; with physical S_T retain S_T on both sides',
        cap_identity='E_new_capped = E_old_capped + (U_g-U_g0) + cumulative_old_spill - cumulative_new_spill for identical initial banks, work, credits and payments',
        limitation='Gravity is model-based conservative storage exchange, not a measured separate motor regeneration component or a native contact passivity certificate.',
        signed_both_directions=True,bottom_clipped=False,payments=selected_payments)
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    # Compact1Hz table plus endpoint; original4kHz source remains authoritative.
    keep=np.unique(np.r_[np.arange(0,len(t),4000),len(t)-1])
    with (out/'paired_trace_1Hz.csv').open('w',newline='') as stream:
        writer=csv.writer(stream);writer.writerow(['native_t_end_s','old_bE_J','gravity_settled_shadow_BE_J','Ug_minus_Ug0_J','actual_Pa_W','signed_deltaUg_over_dt_W','residual_power_W','new_upper_spill_J'])
        writer.writerows(zip(te[keep],a['b_E'][keep],new['bank_end_J'][keep],(ug_end-a['U_g_start'][0])[keep],a['P_a'][keep],(du/dt)[keep],residual[keep],new['spill_J'][keep]))
    _shadow_plot(out,t,te,a,ug_end,new,residual,report)
    return report


def _shadow_plot(out,t,te,a,ug_end,new,residual,report):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(4,1,figsize=(12,11),sharex=True,constrained_layout=True)
    actual_new=report.get('actual_new',False)
    axes[0].plot(te,a['b_E'],label='Old-actuator account DIAGNOSTIC SHADOW' if actual_new else 'Stage10 actual bE: whole actuator work',color='#286d9a')
    axes[0].plot(te,new['bank_end_J'],label='ACTUAL native gravity-settled E bank' if actual_new else 'Gravity-settled DIAGNOSTIC SHADOW on same trace',color='#d0742e')
    axes[0].axhline(report['upper_cap_J'],ls=':',color='#999999',label='available cap8J')
    axes[0].axhline(0,color='#333333',lw=.8,label='hard floor0 (never clipped)');axes[0].set(ylabel='Available E bank [J]')
    axes[1].plot(te,ug_end-a['U_g_start'][0],color='#77589b',label='Actual conservative Ug(q_end) - Ug(q0)')
    axes[1].set(ylabel='Potential change [J]')
    axes[2].plot(t,a['P_a'],color='#286d9a',label='Logged actual Pa')
    axes[2].plot(t,(ug_end-a['U_g_start'])/.00025,color='#77589b',ls='--',label='Signed same-step deltaUg/dt')
    axes[2].plot(t,residual,color='#d0742e',label='Residual debit rate (Wa - deltaUg)/dt');axes[2].set(ylabel='Power / interval rate [W]')
    axes[3].plot(t,residual,color='#d0742e',label='Raw native residual rate (not filtered)')
    axes[3].set(ylabel='Residual rate [W]',xlabel='Actual archived time [s]')
    for ax in axes:ax.grid(alpha=.2);ax.legend(loc='best',fontsize=9)
    title=('Actual new-mode nominal prefix, old-account diagnostic shadow\nSame actual native trace; old controller behavior is not inferred from its shadow account' if actual_new else
        'Same physical trace, different signed conservative accounting\nSaved Stage10 trace only: no new QP, admission, backup or controlled-run claim')
    fig.suptitle(title)
    fig.savefig(out/('gravity_actual_nominal.png' if actual_new else 'gravity_shadow_first30.png'),dpi=150);plt.close(fig)


def audit(source,out,*,model_path):
    """Independent new-mode native ledger/pose/work audit; no forward dynamics."""
    import mujoco
    from time import perf_counter
    from .oracle_physics import HumanPort
    from .stage10_enhanced_audit import _force
    began=perf_counter();source,out,model_path=map(Path,(source,out,model_path))
    if out.exists():raise FileExistsError(out)
    config_doc=json.loads((source/'config.json').read_text());cfg=config_doc['config']
    with np.load(source/'physical_log.npz',allow_pickle=False) as raw:a={k:raw[k].copy() for k in raw.files}
    required=('q_end','U_g_end','delta_U_g_J','W_E_debit_J','P_E_residual','P_g_instantaneous','controller_accounting')
    if cfg.get('controller_accounting')!='gravity_settled' or any(k not in a for k in required):
        raise ValueError('actual native gravity-settled mode and endpoint evidence required')
    if not np.all(a['controller_accounting']=='gravity_settled'):raise ValueError('mixed native accounting mode')
    with np.load(source/'initial.npz',allow_pickle=False) as z:ec=float(z['energy']);bh=float(z['B_H'])
    emin=float(np.median(a['E_c']-a['b_E']));initial_ec,initial_bh=ec,bh
    cap=emin+float(cfg['b_E_cap_J']);hcap=float(cfg['H_cap_J'])
    payments=json.loads((source/'transfers.json').read_text());inputs=json.loads((source/'inputs.json').read_text())
    ticks=json.loads((source/'ticks.json').read_text());events=json.loads((source/'events.json').read_text())
    summary=json.loads((source/'summary.json').read_text()) if (source/'summary.json').exists() else {}
    site_doc=source/'human_contact_site.json';entry=source/'entry_Yield.json'
    program=None
    if entry.exists():program=json.loads(entry.read_text()).get('actual_program')
    if site_doc.exists():
        site=json.loads(site_doc.read_text());body=site['body'];local=site.get('local',site.get('local_m'))
    elif program is not None:body,local=program['body'],program['local']
    elif inputs and 'body' in inputs[0]:body,local=inputs[0]['body'],inputs[0]['local']
    else:
        body=cfg.get('human_body');local=cfg.get('human_local_m',cfg.get('human_local'))
        if body is None or local is None:raise ValueError('mapped material-point metadata required')
    if program is None:
        # Component prefixes need not reach Yield, but their installed input
        # records still define the exact declared linear/quintic hand formula.
        episodes=[]
        for record in inputs:
            if record.get('body')!=body or not np.array_equal(np.asarray(record.get('local')),np.asarray(local)):
                raise ValueError('input material point differs from native observed port')
            start=float(record['time_s']);duration=float(record['anchor_duration_s']);initial=np.asarray(record['anchor'])
            kind=record.get('anchor_kind','quintic');final=np.asarray(record['anchor_final'])
            endpoint=(final-initial)/duration if kind=='linear' else final
            episodes.append(dict(start=start,ramp=float(record['ramp_s']),hold=float(record['hold_s']),K=record['K'],D=record['D'],
                anchor=dict(kind=kind,start=start,duration=duration,initial=initial.tolist(),endpoint=endpoint.tolist())))
        program=dict(body=body,local=np.asarray(local).tolist(),episodes=episodes)
    m=mujoco.MjModel.from_binary_path(str(model_path));d=mujoco.MjData(m);end=mujoco.MjData(m)
    port=HumanPort(m,body,local);dt=float(m.opt.timestep)
    if abs(dt-.00025)>1e-15:raise ValueError('expected original native .25ms step')
    reference_z=float(cfg.get('gravity_reference_z',-.55));origin=np.array([0.,0.,reference_z])
    def potential(data,q):
        data.qpos[:]=q;mujoco.mj_kinematics(m,data);mujoco.mj_comPos(m,data)
        return -float(np.sum(m.body_mass[:,None]*(data.xipos-origin)*m.opt.gravity))
    errors={k:0. for k in ('Ug_start_J','Ug_end_J','deltaUg_J','residual_debit_J','residual_rate_W','actual_Pa_W','P_g_instantaneous_W','point_m','point_velocity_m_s','human_power_W','script_force_N','account_post_J','account_start_J','payment_J','upper_spill_J')}
    count=len(a['t']);pay=0;total_paid=0.;work=0.;gravity=0.;credit=0.;human=0.;spillE=0.;spillH=0.
    minimum=np.array([ec-emin,bh]);maxclosure=0.;force_checked=program is not None
    com_jac=np.zeros((3,m.nv));table=m.geom('tabletop').id;point_table_gap=float('inf');point_vertical=float('inf')
    for i,t in enumerate(a['t']):
        while pay<len(payments) and float(payments[pay]['time_s'])<=float(t)+1e-9:
            p=payments[pay]
            if abs(float(p['time_s'])-float(t))>1e-9:raise ValueError('payment not aligned to next actual native step')
            errors['payment_J']=max(errors['payment_J'],float(np.max(abs(np.array([ec-emin,bh])-p['before_J']))))
            amount=float(p['delta_J']);ec-=amount;bh+=amount;total_paid+=amount
            errors['payment_J']=max(errors['payment_J'],float(np.max(abs(np.array([ec-emin,bh])-p['after_J']))));pay+=1
        errors['account_start_J']=max(errors['account_start_J'],abs(ec-float(a['E_c_start'][i])),abs(bh-float(a['B_H_start'][i])))
        u0=potential(d,a['q'][i]);u1=potential(end,a['q_end'][i]);du=u1-u0
        errors['Ug_start_J']=max(errors['Ug_start_J'],abs(u0-float(a['U_g_start'][i])))
        errors['Ug_end_J']=max(errors['Ug_end_J'],abs(u1-float(a['U_g_end'][i])))
        errors['deltaUg_J']=max(errors['deltaUg_J'],abs(du-float(a['delta_U_g_J'][i])))
        pa=float(a['tau_a'][i]@a['qvel'][i]);debit=dt*pa-du
        errors['actual_Pa_W']=max(errors['actual_Pa_W'],abs(pa-float(a['P_a'][i])))
        errors['residual_debit_J']=max(errors['residual_debit_J'],abs(debit-float(a['W_E_debit_J'][i])))
        errors['residual_rate_W']=max(errors['residual_rate_W'],abs(debit/dt-float(a['P_E_residual'][i])))
        d.qvel[:]=a['qvel'][i];point,velocity,*_=port.sample(d,a['human_force'][i]);ph=-float(a['human_force'][i]@velocity)
        mujoco.mj_jacSubtreeCom(m,d,com_jac,0)
        pg=float((-float(m.body_subtreemass[0])*(com_jac.T@m.opt.gravity))@a['qvel'][i])
        errors['P_g_instantaneous_W']=max(errors['P_g_instantaneous_W'],abs(pg-float(a['P_g_instantaneous'][i])))
        table_R=d.geom_xmat[table].reshape(3,3);table_half=m.geom_size[table];table_c=d.geom_xpos[table]
        box_delta=abs((point-table_c)@table_R)-table_half
        gap=float(np.linalg.norm(np.maximum(box_delta,0.))+min(float(box_delta.max()),0.))
        point_table_gap=min(point_table_gap,gap);point_vertical=min(point_vertical,float(point[2]-(table_c[2]+abs(table_R[2])@table_half)))
        errors['point_m']=max(errors['point_m'],float(abs(point-a['human_point'][i]).max()))
        errors['point_velocity_m_s']=max(errors['point_velocity_m_s'],float(abs(velocity-a['human_velocity'][i]).max()))
        errors['human_power_W']=max(errors['human_power_W'],abs(ph-float(a['p_H'][i])),abs(-ph-float(a['human_generalized_power'][i])))
        if force_checked:errors['script_force_N']=max(errors['script_force_N'],float(abs(_force(program['episodes'],float(t),point,velocity)-a['human_force'][i]).max()))
        step_credit=dt*float(a['c_T'][i]+a['c_R'][i]);ec=ec+step_credit-dt*pa+du;bh-=dt*ph
        se=max(0.,ec-cap);sh=max(0.,bh-hcap);ec-=se;bh-=sh
        errors['upper_spill_J']=max(errors['upper_spill_J'],abs(se-float(a['spill_E_J'][i])),abs(sh-float(a['spill_H_J'][i])))
        errors['account_post_J']=max(errors['account_post_J'],abs(ec-float(a['E_c'][i])),abs(bh-float(a['B_H'][i])))
        work+=dt*pa;gravity+=du;credit+=step_credit;human+=dt*ph;spillE+=se;spillH+=sh
        expected=np.array([initial_ec+credit-work+gravity-spillE-total_paid,initial_bh-human-spillH+total_paid])
        maxclosure=max(maxclosure,float(np.max(abs(np.array([ec,bh])-expected))))
        minimum=np.minimum(minimum,[ec-emin,bh])
    # A final bookkeeping jump may coincide with the last physical endpoint.
    # It has no additional potential/work term and is never a hidden tail step.
    while pay<len(payments):
        p=payments[pay]
        if abs(float(p['time_s'])-float(a['t_end'][-1]))>1e-9:
            raise ValueError('unconsumed payment beyond saved native interval')
        errors['payment_J']=max(errors['payment_J'],float(np.max(abs(np.array([ec-emin,bh])-p['before_J']))))
        amount=float(p['delta_J']);ec-=amount;bh+=amount;total_paid+=amount
        errors['payment_J']=max(errors['payment_J'],float(np.max(abs(np.array([ec-emin,bh])-p['after_J']))));pay+=1
        minimum=np.minimum(minimum,[ec-emin,bh])
    maxclosure=max(maxclosure,abs(ec-(initial_ec+credit-work+gravity-spillE-total_paid)),abs(bh-(initial_bh-human-spillH+total_paid)))
    continuity=float(abs(a['q_end'][:-1]-a['q'][1:]).max()) if count>1 else 0.
    pp=np.asarray([base.get('mode') for base in ticks]);native_modes=np.repeat(pp,4)
    if len(native_modes)!=count:raise ValueError('native/control rows do not align')
    yielding=np.isin(native_modes,['Yield','TerminalYield']);positive_yield=float(np.maximum(a['p_H'][yielding],0).sum()*dt)
    delta_error=0.;qp_count=0;qp_intervals=[];tt=np.asarray([x['t_s'] for x in ticks]);correction=np.zeros(len(ticks),bool)
    for i,tick in enumerate(ticks):
        row=tick.get('qp',{})
        if tick['mode']!='Track' or tick.get('pending_command',False) or 'nominal_Nm' not in row:continue
        value=float(abs(a['tau_a'][4*i]-np.asarray(row['nominal_Nm'])).max());logged=float(tick.get('qp_delta_peak_Nm',row.get('delta_peak_Nm',np.nan)))
        delta_error=max(delta_error,abs(value-logged));correction[i]=value>.01
    if correction.any():
        indices=np.flatnonzero(correction)
        for group in np.split(indices,np.flatnonzero(np.diff(indices)>1)+1):qp_intervals.append([float(tt[group[0]]),float(tt[group[-1]]+.001)])
        qp_count=int(correction.sum())
    guards=[]
    for kind in ('human_guard_brake','controller_guard_terminal_latch'):
        found=next((e for e in events if e.get('kind')==kind),None)
        if found:
            i=int(np.argmin(abs(tt-float(found['time']))));tick=ticks[i]
            guards.append(dict(kind=kind,time_s=float(found['time']),pre_mode=ticks[i-1]['mode'] if i else None,dispatch_mode=tick['mode'],banks_J=tick['actual_balances_J'],raw_J=tick['raw_theta_J'],shaped_J=tick['theta_qp_J'],reserve_J=tick['reserves_J'],no_QP=not tick.get('qp_allowed',True)))
    # Reuse the accepted physical-row reader with its loader bound to this
    # exact archived compiled plant, never to a later/current scene XML.
    from . import scene
    from .stage9_evidence import physical_checks
    from .dual_fast_step import force_lower_satisfied
    original_loader=scene.load_model
    try:
        scene.load_model=lambda *args,**kwargs:mujoco.MjModel.from_binary_path(str(model_path))
        with np.load(source/'initial.npz',allow_pickle=False) as z:previous=z['previous'].copy()
        physical=physical_checks(a,native_modes,previous,Track_force_low_N=cfg.get('Track_force_low_N',6.),
            tool_speed_m_s=cfg.get('tool_speed_m_s',.2))
    finally:scene.load_model=original_loader
    fn=a['task_force'][:,2];track=native_modes=='Track'
    checks=dict(native_gravity_mode=bool(np.all(a['controller_accounting']=='gravity_settled')),
        actual_compiled_Ug_endpoints=max(errors['Ug_start_J'],errors['Ug_end_J'])<=1e-10,
        signed_deltaUg_once=errors['deltaUg_J']<=1e-10,
        actual_physical_Pa=errors['actual_Pa_W']<=1e-10,
        conservative_instantaneous_power=errors['P_g_instantaneous_W']<=1e-9,
        actual_residual_work=errors['residual_debit_J']<=1e-10 and errors['residual_rate_W']<=1e-7,
        chronological_ledger_and_upper_caps=errors['account_post_J']<=1e-10 and errors['upper_spill_J']<=1e-10,
        actual_logged_start_balances=errors['account_start_J']<=1e-10,
        atomic_paid_exchange=errors['payment_J']<=1e-10,
        physical_pose_continuity=continuity<=1e-12,
        same_actual_material_point=errors['point_m']<=1e-10 and errors['point_velocity_m_s']<=1e-10,
        independently_signed_human_power=errors['human_power_W']<=1e-10,
        no_actual_lower_clipping_or_floor_crossing=bool(np.min(a['b_E'])>=0 and np.min(a['B_H'])>=0 and np.min(minimum)>=0),
        exact_applied_QP_delta=delta_error<=1e-9,
        no_unverified_dissipation_credit=bool(np.all(a['c_T']==0) and np.all(a['c_R']==0)),
        native_Yield_power=bool(np.max(a['p_H'][yielding],initial=0)<=1e-7))
    checks.update(physical['checks'])
    checks['actual_native_task_force_cap']=bool(fn.max()<=15.+1e-7)
    checks['actual_native_Track_force_floor']=force_lower_satisfied(fn[track],cfg.get('Track_force_low_N',6.))
    checks['mapped_human_point_clear_of_table']=bool(point_table_gap>=0.)
    if force_checked:checks['independent_known_spring_force']=errors['script_force_N']<=1e-9
    result=dict(schema='stage11-independent-native-gravity-audit-v1',passed=all(checks.values()),checks=checks,
        run=str(source.resolve()),model=dict(path=str(model_path.resolve()),sha256=sha(model_path),gravity=m.opt.gravity.tolist(),body_gravcomp=m.body_gravcomp.tolist()),
        controller_accounting='gravity_settled',gravity_reference_z=reference_z,human_site=dict(body=body,local=np.asarray(local).tolist()),
        native_samples=count,control_ticks=len(ticks),errors=errors,logged_start_note='inverse arithmetic can differ by roundoff; raw measured post-step and signed work are independently checked',
        minimum_banks_J=minimum.tolist(),final_banks_J=[ec-emin,bh],actual_actuator_work_J=work,conservative_exchange_J=gravity,residual_work_J=work-gravity,
        paid_J=total_paid,paid_count=pay,spill_E_J=spillE,spill_H_J=spillH,signed_human_work_J=human,max_chronological_closure_J=maxclosure,
        Gdotq_left_quadrature_minus_deltaUg_J=float((a['P_g_instantaneous']*dt-a['delta_U_g_J']).sum()),
        continuous_q_end_to_next_start_error=continuity,actual_nonpending_Track_QP_delta_error_Nm=delta_error,actual_QP_steps_above_0p01Nm=qp_count,actual_QP_intervals_s=qp_intervals,
        actual_guard_events=guards,E_guard_observed=any(x['kind']=='controller_guard_terminal_latch' for x in guards),
        Yield_positive_work_J=positive_yield,Yield_max_positive_pH_W=float(np.max(a['p_H'][yielding],initial=0)),
        physical=physical,human_point_table_min_box_gap_m=point_table_gap,human_point_min_vertical_table_clearance_m=point_vertical,
        declared_summary=summary,wall_seconds=perf_counter()-began,sources={name:sha(source/name) for name in ('physical_log.npz','config.json','initial.npz','transfers.json','ticks.json','events.json')},
        scope='Independent saved native work/potential/material-point audit; no dynamics, new control, continuous intersample or unknown-gravity claim')
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');return result


def compare_actual_nominal(source,out,*,seconds=30.,legacy=None):
    """Actual new-run nominal prefix plus old-account shadow on that same tape."""
    source,out=Path(source),Path(out);out.mkdir(parents=True,exist_ok=False)
    cfg=json.loads((source/'config.json').read_text())['config']
    if cfg.get('controller_accounting')!='gravity_settled':raise ValueError('actual new gravity mode required')
    with np.load(source/'physical_log.npz',allow_pickle=False) as raw:
        begin=float(raw['t'][0]);ids=np.flatnonzero(raw['t_end']<=begin+seconds+1e-9)
        if not len(ids) or raw['t_end'][ids[-1]]<begin+seconds-1e-8:raise ValueError('requested full nominal prefix not yet archived')
        keys=('t','t_end','q','qvel','tau_a','P_a','p_H','human_force','task_force','U_g_start','U_g_end','delta_U_g_J','b_E','B_H','spill_E_J','c_T','c_R')
        a={k:raw[k][ids].copy() for k in keys}
    payments=[p for p in json.loads((source/'transfers.json').read_text()) if begin-1e-9<=p['time_s']<begin+seconds-1e-9]
    if payments or np.any(a['human_force']) or np.any(a['p_H']):raise ValueError('declared no-human/no-payment nominal prefix required')
    dt=.00025;wa=a['P_a']*dt;du=a['delta_U_g_J'];credits=(a['c_T']+a['c_R'])*dt
    initial=float(cfg['b_E0_J']);cap=float(cfg['b_E_cap_J'])
    old=reaccount(wa,np.zeros_like(du),initial_J=initial,cap_J=cap,credits_J=credits)
    new=reaccount(wa,du,initial_J=initial,cap_J=cap,credits_J=credits)
    parity=None
    if legacy is not None:
        legacy=Path(legacy)
        with np.load(legacy/'physical_log.npz',allow_pickle=False) as oldlog:
            if len(oldlog['t'])>=len(ids) and np.max(abs(oldlog['t'][:len(ids)]-a['t']))<=1e-9:
                parity={k:dict(bitwise_equal=bool(np.array_equal(a[k],oldlog[k][:len(ids)])),max_abs_error=float(abs(a[k]-oldlog[k][:len(ids)]).max())) for k in ('q','qvel','tau_a','P_a','human_force','task_force')}
            else:parity=dict(comparable=False,reason='absolute native time nodes differ')
    result=dict(schema='stage11-actual-nominal-gravity-comparison-v1',source=str(source.resolve()),
        interval_s=[float(a['t'][0]),float(a['t_end'][-1])],native_samples=len(ids),controller_accounting='gravity_settled',
        actual_new_start_peak_min_end_J=[initial,float(max(initial,a['b_E'].max())),float(min(initial,a['b_E'].min())),float(a['b_E'][-1])],
        diagnostic_old_shadow_start_peak_min_end_J=[initial,float(max(initial,old['bank_end_J'].max())),float(min(initial,old['bank_end_J'].min())),float(old['bank_end_J'][-1])],
        actual_new_vs_independent_reaccount_error_J=float(abs(a['b_E']-new['bank_end_J']).max()),
        actual_new_upper_spill_J=float(a['spill_E_J'].sum()),diagnostic_old_upper_spill_J=float(old['spill_J'].sum()),
        actual_work_J=float(wa.sum()),signed_conservative_exchange_J=float(du.sum()),residual_debit_J=float((wa-du).sum()),
        potential_peak_to_peak_J=float(np.ptp(np.r_[a['U_g_start'][0],a['U_g_end']])),
        human_work_J=0.,paid_J=0.,credits_J=float(credits.sum()),BH_min_max_J=[float(a['B_H'].min()),float(a['B_H'].max())],
        old_Stage10_physical_prefix_parity=parity,
        scope='ACTUAL new-mode no-human native prefix; old mode is a diagnostic same-tape account only, unless the independently saved legacy physical-parity fields explicitly match',
        source_sha256=sha(source/'physical_log.npz'))
    plot_a=dict(P_a=a['P_a'],U_g_start=a['U_g_start'],b_E=old['bank_end_J'])
    new_plot=dict(new,bank_end_J=a['b_E'])
    _shadow_plot(out,a['t'],a['t_end'],plot_a,a['U_g_end'],new_plot,(wa-du)/dt,dict(upper_cap_J=cap,actual_new=True))
    result['plot']=str((out/'gravity_actual_nominal.png').resolve())
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


def audit_protocol(source,out):
    """Mode-independent input/dwell/payment checks using actual new-bank logs.

    This deliberately does not call the legacy whole-Pa account profiler.
    The separate native audit checks the gravity-settled chronology itself.
    """
    from .stage9_evidence import gate_checks,raw_primary_input_coverage,applied_input_windows,error_metrics
    source,out=Path(source),Path(out)
    if out.exists():raise FileExistsError(out)
    read=lambda name:json.loads((source/name).read_text())
    config=read('config.json')['config'];ticks=read('ticks.json');inputs=read('inputs.json')
    gates=read('rounds.json');payments=read('transfers.json');summary=read('summary.json')
    if config.get('controller_accounting')!='gravity_settled':raise ValueError('actual new-mode protocol required')
    with np.load(source/'physical_log.npz',allow_pickle=False) as raw:
        a={k:raw[k].copy() for k in ('t','t_end','E_c_start','B_H_start','E_c','b_E','B_H','human_force','task_force')}
    tt=np.asarray([x['t_s'] for x in ticks]);modes=np.repeat(np.asarray([x['mode'] for x in ticks]),4)
    if len(modes)!=len(a['t']):raise ValueError('native and controller clocks do not align')
    cap=float(config['H_cap_J']);dwell=float(config['no_contact_dwell_s']);emin=float(np.median(a['E_c']-a['b_E']))
    gate_results=gate_checks(gates,inputs,ticks,a['B_H_start'][::4],cap_J=cap,dwell_s=dwell)
    coverage=raw_primary_input_coverage(a['t'],a['human_force'],inputs,gate_results)
    windows=applied_input_windows(source,inputs,ticks,float(a['t'][0]),float(a['t_end'][-1]),gate_results)
    begin=float(a['t'][0]);latch=summary.get('latch_time_s');payment_checks=[]
    for p in payments:
        t=float(p['time_s']);amount=float(p['delta_J']);before=np.asarray(p['before_J']);after=np.asarray(p['after_J'])
        active=any(float(e['time_s'])-1e-9<=t<=float(e['end_s'])+1e-9 for e in inputs)
        cleared=max([begin]+[float(e['end_s']) for e in inputs if float(e['end_s'])<t-1e-9])
        native=np.flatnonzero(abs(a['t']-t)<=1e-9)
        if len(native):
            actual=np.array([a['E_c_start'][native[0]]-emin,a['B_H_start'][native[0]]])
        elif abs(t-float(a['t_end'][-1]))<=1e-9:actual=np.asarray(summary['final_balances_J'])
        else:actual=np.array([np.nan,np.nan])
        checks=dict(allowed_mode=p.get('mode') in ('Track','Yield'),independently_input_off=not active,
            independent_contiguous_dwell=t-cleared>=dwell-1e-9,reported_inactive=p.get('contact_active') is False,
            reported_dwell=float(p.get('no_contact_duration_s',-1))>=dwell-1e-9,
            paired_continuation=p.get('continuation_verified') is True,
            rate_bound=0.<amount<=float(config['transfer_rate_J_s'])*.01+1e-12,
            exactly_conserved_jump=bool(np.max(abs(after-before-[-amount,amount]))<=1e-12),
            actual_post_payment=bool(np.max(abs(after-actual))<=1e-10),
            caps_and_floors=bool(np.all(after>=0) and after[1]<=cap+1e-12 and after[0]<=float(config['b_E_cap_J'])+1e-12),
            before_terminal_latch=latch is None or t<float(latch)-1e-9)
        payment_checks.append(dict(time_s=t,amount_J=amount,passed=all(checks.values()),checks=checks))
    checks=dict(all_onsets_full_captured_certified=bool(inputs) and all(x['passed'] for x in gate_results),
        installed_input_window_coverage=windows['passed'],raw_force_zero_outside_gated_windows=coverage['passed'],
        every_payment_admitted=all(x['passed'] for x in payment_checks),
        payments_at_slow_rate=all(b['time_s']-a0['time_s']>=.01-1e-9 for a0,b in zip(payments,payments[1:])))
    tracking={}
    if float(config.get('force_amplitude_N',float('nan')))==0.:
        fn=a['task_force'][:,2];track=modes=='Track'
        def errors(mask):return error_metrics(fn[mask],np.full(int(mask.sum()),10.),a['t'][mask])
        tracking=dict(reference_N=10.,reference_provenance='fixed declared10N scenario and frozen CircularForceController.force_reference; native Fd channel not separately logged',
            scope='raw native task normal force minus constant Track reference; Brake/Yield excluded; Recover approach/ramp not assigned10N',
            first30_no_human_Track=errors(track&(a['t']<begin+30.-1e-9)&np.all(a['human_force']==0.,axis=1)),
            in_Track_inputs={e['name']:errors(track&(a['t']>=float(e['time_s'])-1e-9)&(a['t']<float(e['end_s'])-1e-9)) for e in inputs},
            all_Track=errors(track))
    result=dict(schema='stage11-independent-gates-payments-v1',passed=all(checks.values()),checks=checks,
        run=str(source.resolve()),actual_onsets=gate_results,known_input_windows=windows,raw_force_coverage=coverage,
        payments=payment_checks,paid_J=sum(float(x['delta_J']) for x in payments),force_tracking=tracking,
        scope='saved-data checks of actual scheduled activity, full-bank onset and conservative paid jumps; new-bank native closure/continuation is separately audited',
        sources={name:sha(source/name) for name in ('physical_log.npz','ticks.json','inputs.json','rounds.json','transfers.json','summary.json')})
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');return result


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='command',required=True)
    p=sub.add_parser('shadow');p.add_argument('--results',required=True,type=Path);p.add_argument('--out',required=True,type=Path);p.add_argument('--seconds',type=float,default=30.)
    p=sub.add_parser('audit');p.add_argument('--results',required=True,type=Path);p.add_argument('--out',required=True,type=Path);p.add_argument('--model',required=True,type=Path)
    p=sub.add_parser('compare');p.add_argument('--results',required=True,type=Path);p.add_argument('--out',required=True,type=Path);p.add_argument('--seconds',type=float,default=30.);p.add_argument('--legacy',type=Path)
    p=sub.add_parser('protocol');p.add_argument('--results',required=True,type=Path);p.add_argument('--out',required=True,type=Path)
    args=parser.parse_args(argv)
    if args.command=='shadow':
        result=shadow(args.results,args.out,seconds=args.seconds)
        print(json.dumps({k:result[k] for k in ('scope','native_samples','old_available_start_peak_min_end_J','new_available_start_peak_min_end_J','actual_actuator_work_J','conservative_delta_Ug_J','residual_work_J','old_upper_spill_J','new_upper_spill_J','new_max_closure_error_J','mapped_old_coordinate_max_error_J')}))
    elif args.command=='audit':
        result=audit(args.results,args.out,model_path=args.model)
        print(json.dumps({k:result[k] for k in ('passed','checks','native_samples','minimum_banks_J','actual_actuator_work_J','conservative_exchange_J','residual_work_J','actual_guard_events','wall_seconds')}))
    elif args.command=='compare':
        result=compare_actual_nominal(args.results,args.out,seconds=args.seconds,legacy=args.legacy)
        print(json.dumps({k:result[k] for k in ('scope','native_samples','actual_new_start_peak_min_end_J','diagnostic_old_shadow_start_peak_min_end_J','actual_new_vs_independent_reaccount_error_J','actual_new_upper_spill_J','diagnostic_old_upper_spill_J','actual_work_J','signed_conservative_exchange_J','residual_debit_J')}))
    else:
        result=audit_protocol(args.results,args.out)
        print(json.dumps({k:result[k] for k in ('passed','checks','paid_J','force_tracking')}))


if __name__=='__main__':main()
