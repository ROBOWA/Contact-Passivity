"""Independent read-only native-log accounting and applied-QP audit for Stage10 A.

This reader never advances a simulation, computes a controller command, changes
a saved state, or infers force from an estimator. Kinematics are evaluated at
the actual archived poses. The input formula is independently evaluated from
the immutable declared spring/anchor program; ledger arithmetic is evaluated
chronologically from actual applied work and explicit conserved payments.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np


def _read(path):
    return json.loads(Path(path).read_text())


def _hash(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _force(episodes, t, point, velocity):
    """Independent Eq.9a + declared quintic contact activation/anchor algebra."""
    for e in episodes:
        u=t-float(e['start']);r=float(e['ramp']);h=float(e['hold'])
        if not 0.<u<2*r+h:
            continue
        x=u/r if u<r else (2*r+h-u)/r if u>r+h else 1.
        g=x**3*(10.-15.*x+6.*x*x)
        a=e['anchor'];initial=np.asarray(a['initial']);end=np.asarray(a['endpoint'])
        if a['kind']=='linear':
            position=initial+(t-float(a['start']))*end;speed=end
        elif a['kind']=='quintic':
            s=float(np.clip((t-float(a['start']))/float(a['duration']),0.,1.))
            blend=s**3*(10.-15.*s+6.*s*s)
            slope=30.*s*s*(1.-s)**2/float(a['duration'])
            position=initial+blend*(end-initial);speed=slope*(end-initial)
        else:
            raise ValueError('unsupported archived anchor')
        return (g*np.asarray(e['K']))@(position-point)+(g*np.asarray(e['D']))@(speed-velocity)
    return np.zeros(3)


def run(run, out, *, baseline=None):
    started=perf_counter();run=Path(run);out=Path(out)
    summary=_read(run/'summary.json')
    if summary.get('first_failure') is not None:
        raise ValueError('complete accepted fixture required for this final-run audit')
    config=_read(run/'config.json')['config'];rows=_read(run/'ticks.json')
    payments=_read(run/'transfers.json');inputs=_read(run/'inputs.json')
    events=_read(run/'events.json');entry=_read(run/'entry_Yield.json')
    program=entry['actual_program']
    with np.load(run/'physical_log.npz',allow_pickle=False) as z:
        a={k:z[k].copy() for k in z.files}
    with np.load(run/'initial.npz',allow_pickle=False) as z:
        ec=float(z['energy']);bh=float(z['B_H'])
    # The executed stage9.initialize ledger defines E_min=1J. The archived
    # HybridSnapshot stores Ec, not that fixed parameter; verify it against
    # both native channels instead of inventing an NPZ field.
    emin=1.
    # Only a model is created: no integration or controller invocation occurs.
    from .circular_reference import make_circle_sim
    model=make_circle_sim(record=False).model;data=mujoco.MjData(model)
    body=model.body(program['body']).id;local=np.asarray(program['local'])
    jac=np.zeros((3,model.nv));dt=float(model.opt.timestep)
    Ecap=emin+float(config['b_E_cap_J']);Hcap=float(config['H_cap_J'])
    pay=0;settlement_error=0.;start_error=0.;jump_error=0.;spill_error=0.
    point_error=velocity_error=power_error=actuator_power_error=force_error=0.
    paid_total=0.;sample_min=[ec-emin,bh];sample_max=[ec-emin,bh]
    for i,t in enumerate(a['t']):
        while pay<len(payments) and float(payments[pay]['time_s'])<=t+1e-9:
            p=payments[pay]
            if abs(float(p['time_s'])-float(t))>1e-9:
                raise ValueError('payment not aligned with actual next native sample')
            jump_error=max(jump_error,float(np.max(abs(np.asarray([ec-emin,bh])-p['before_J']))))
            amount=float(p['delta_J']);ec-=amount;bh+=amount;paid_total+=amount
            jump_error=max(jump_error,float(np.max(abs(np.asarray([ec-emin,bh])-p['after_J']))));pay+=1
        start_error=max(start_error,abs(ec-float(a['E_c_start'][i])),abs(bh-float(a['B_H_start'][i])))
        ec+=dt*(float(a['c_T'][i])+float(a['c_R'][i])-float(a['P_a'][i]))
        bh-=dt*float(a['p_H'][i]);se=max(0.,ec-Ecap);sh=max(0.,bh-Hcap)
        ec-=se;bh-=sh
        spill_error=max(spill_error,abs(se-float(a['spill_E_J'][i])),abs(sh-float(a['spill_H_J'][i])))
        settlement_error=max(settlement_error,abs(ec-float(a['E_c'][i])),abs(bh-float(a['B_H'][i])))
        sample_min=np.minimum(sample_min,[ec-emin,bh]).tolist();sample_max=np.maximum(sample_max,[ec-emin,bh]).tolist()
        data.qpos[:]=a['q'][i];data.qvel[:]=a['qvel'][i]
        mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        point=data.xpos[body]+data.xmat[body].reshape(3,3)@local
        mujoco.mj_jac(model,data,jac,None,point,body);velocity=jac@data.qvel
        point_error=max(point_error,float(np.max(abs(point-a['human_point'][i]))))
        velocity_error=max(velocity_error,float(np.max(abs(velocity-a['human_velocity'][i]))))
        ph=-float(np.asarray(a['human_force'][i])@velocity)
        power_error=max(power_error,abs(ph-float(a['p_H'][i])),abs(-ph-float(a['human_generalized_power'][i])))
        actuator_power_error=max(actuator_power_error,abs(float(a['tau_a'][i]@a['qvel'][i])-float(a['P_a'][i])))
        force_error=max(force_error,float(np.max(abs(_force(program['episodes'],float(t),point,velocity)-a['human_force'][i]))))
    # A final physical-end bookkeeping jump is valid but never a new sample.
    while pay<len(payments):
        p=payments[pay]
        if abs(float(p['time_s'])-float(a['t_end'][-1]))>1e-9:
            raise ValueError('payment beyond saved physical interval')
        jump_error=max(jump_error,float(np.max(abs(np.asarray([ec-emin,bh])-p['before_J']))))
        amount=float(p['delta_J']);ec-=amount;bh+=amount;paid_total+=amount
        jump_error=max(jump_error,float(np.max(abs(np.asarray([ec-emin,bh])-p['after_J']))));pay+=1
    tt=np.asarray([r['t_s'] for r in rows]);modes=np.asarray([r['mode'] for r in rows])
    nonpending=np.asarray([not bool(r.get('pending_command',False)) for r in rows])
    actual_tau=a['tau_a'][::4];delta=np.full(len(rows),np.nan);delta_error=0.;candidate_error=0.
    valid=np.zeros(len(rows),bool)
    for i,r in enumerate(rows):
        qp=r.get('qp',{})
        if r['mode']!='Track' or not nonpending[i] or 'nominal_Nm' not in qp:
            continue
        valid[i]=True;delta[i]=float(np.max(abs(actual_tau[i]-np.asarray(qp['nominal_Nm']))))
        logged=float(r.get('qp_delta_peak_Nm',qp['delta_peak_Nm']))
        delta_error=max(delta_error,abs(delta[i]-logged))
        candidate_error=max(candidate_error,float(np.max(abs(actual_tau[i]-np.asarray(qp['torque_Nm'])))))
    episode_metrics=[]
    for inp in inputs:
        s=valid&(tt>=float(inp['time_s'])-1e-9)&(tt<float(inp['end_s'])-1e-9)
        meaningful=s&(delta>.01)
        episode_metrics.append(dict(name=inp['name'],Track_nonpending_ticks=int(s.sum()),
            actual_QP_above_0p01Nm_ticks=int(meaningful.sum()),actual_QP_above_0p01Nm_s=float(meaningful.sum()*.001),
            actual_QP_peak_Nm=float(np.max(delta[s],initial=0.)),
            B_H_min_during_meaningful_J=float(a['B_H_start'][::4][meaningful].min()) if meaningful.any() else None,
            first_s=float(tt[np.flatnonzero(meaningful)[0]]) if meaningful.any() else None,
            last_s=float(tt[np.flatnonzero(meaningful)[-1]]) if meaningful.any() else None))
    baseline_result=None
    if baseline is not None:
        baseline=Path(baseline)
        # The enhancement first changes only the medium input installed1ms
        # before onset. Compare the causal physical prefix before installation.
        stop=float(next(i['installed_s'] for i in inputs if i['name']=='medium'))
        n=int(np.searchsorted(a['t'],stop-1e-9));details={}
        with np.load(baseline/'physical_log.npz',allow_pickle=False) as b:
            if len(b['t'])<n or np.max(abs(a['t'][:n]-b['t'][:n]))>1e-9:
                baseline_result=dict(comparable=False,reason='actual timelines differ before enhancement')
            else:
                for key in ('q','qvel','tau_a','human_force','E_c','B_H','task_force'):
                    details[key]=dict(bitwise_equal=bool(np.array_equal(a[key][:n],b[key][:n])),max_abs_error=float(np.max(abs(a[key][:n]-b[key][:n]))))
                baseline_result=dict(comparable=True,until_before_s=stop,native_samples=n,arrays=details,
                    all_compared_bitwise_equal=all(v['bitwise_equal'] for v in details.values()))
    nm=np.repeat(modes,4);yielding=np.isin(nm,['Yield','TerminalYield'])
    def guard_record(kind):
        selected=[e for e in events if e.get('kind')==kind]
        if not selected:return None
        latch=float(selected[0]['time']);j=int(np.argmin(abs(tt-latch)));r=rows[j]
        preceding=modes[j-1] if j else None
        at=[e for e in events if abs(float(e.get('time',-1))-latch)<=1e-9]
        received=[e for e in events if e.get('kind')=='reserve_received' and float(e['time'])<=latch+1e-9]
        raw=r.get('raw_theta_J');banks=[float(a['E_c_start'][4*j])-emin,float(a['B_H_start'][4*j])]
        return dict(time_s=latch,previous_tick_mode=preceding,dispatch_mode=r['mode'],
            raw_theta_J=r.get('raw_theta_J'),actual_start_balances_J=[float(a['E_c_start'][4*j])-emin,float(a['B_H_start'][4*j])],
            shaped_theta_J=r.get('theta_qp_J'),reserves_J=r.get('reserves_J'),
            reserve_order=r.get('reserve_order'),reserve_age_s=r.get('reserve_age_s'),
            latest_received_packet=received[-1] if received else None,
            E_guard_condition=bool(raw is not None and banks[0]<=raw[0]),
            H_guard_condition=bool(raw is not None and banks[1]<=raw[1]),
            guard=r.get('guard'),pending_command=bool(r.get('pending_command',False)),
            event_kinds=[e.get('kind') for e in at],
            no_post_latch_Track_Recover=not np.isin(modes[j:],['Track','Recover','Yield']).any(),
            no_post_latch_transfer=not any(float(p['time_s'])>=latch-1e-9 for p in payments))
    guard_detail=guard_record('controller_guard_terminal_latch')
    human_guard_detail=guard_record('human_guard_brake')
    # Ordinary H-triggered Yield is intentionally recoverable. Do not apply
    # terminal no-restart labels to its subsequent ordinary recovery.
    if human_guard_detail is not None:
        human_guard_detail.pop('no_post_latch_Track_Recover')
        human_guard_detail.pop('no_post_latch_transfer')
    checks=dict(executed_controller_floor=float(np.max(abs(a['E_c']-a['b_E']-emin)))<=1e-12,
        native_control_count=len(a['t'])==4*len(rows),
        native_control_times=float(np.max(abs(a['t'][::4]-tt)))<=1e-9,
        chronological_native_settlement_exact=settlement_error==0.,
        actual_start_accounts_within_logging_precision=start_error<=1e-12,
        payment_before_after_consistent=jump_error<=1e-12,
        upper_spill_exact=spill_error==0.,material_point_kinematics=point_error<=1e-12,
        body_point_velocity=velocity_error<=1e-12,
        point_power_and_independent_generalized_work=power_error<=1e-10,
        applied_actuator_power=actuator_power_error<=1e-10,
        scripted_known_spring_force=force_error<=1e-10,
        actual_Track_QP_delta_matches_logged=delta_error<=1e-10,
        actual_Track_QP_torque_matches_candidate=candidate_error<=1e-10,
        both_zero_floors=min(sample_min)>=0.,physical_account_caps=sample_max[0]<=float(config['b_E_cap_J']) and sample_max[1]<=Hcap,
        sampled_Yield_power=not yielding.any() or float(a['p_H'][yielding].max())<=1e-7)
    result=dict(schema='stage10-independent-enhanced-native-audit-v1',passed=all(checks.values()),checks=checks,
        run=str(run.resolve()),native_rows=len(a['t']),control_ticks=len(rows),wall_seconds=perf_counter()-started,
        native_settlement_max_error_J=settlement_error,actual_start_max_error_J=start_error,
        actual_start_log_scope='dual_ledger.py logs E_c_start by inverse settlement arithmetic; one-ulp differences from chronological pre-state are retained/reported, not rounded to equality',
        payment_before_after_max_error_J=jump_error,spill_max_error_J=spill_error,
        material_point_max_error_m=point_error,body_point_velocity_max_error_m_s=velocity_error,
        human_power_max_error_W=power_error,applied_actuator_power_max_error_W=actuator_power_error,
        independently_recomputed_script_force_max_error_N=force_error,
        actual_nonpending_Track_QP_delta_max_error_Nm=delta_error,
        actual_nonpending_Track_QP_torque_max_error_Nm=candidate_error,
        episodes=episode_metrics,pending_Track_ticks=int(((modes=='Track')&~nonpending).sum()),
        pending_not_counted_as_new_QP=True,minimum_native_post_balances_J=sample_min,
        final_chronological_banks_J=[ec-emin,bh],paid_transfer_count=len(payments),paid_transfer_J=paid_total,
        Yield_max_positive_pH_W=float(max(0.,a['p_H'][yielding].max())) if yielding.any() else None,
        Yield_positive_work_J=float(np.maximum(a['p_H'][yielding],0.).sum()*dt),
        E_guard_dispatch=guard_detail,H_guard_dispatch=human_guard_detail,
        baseline_pre_enhancement_prefix=baseline_result,
        sources={name:dict(bytes=(run/name).stat().st_size,sha256=_hash(run/name)) for name in
            ('initial.npz','config.json','physical_log.npz','ticks.json','transfers.json','inputs.json','entry_Yield.json','summary.json')},
        audit_source_sha256=_hash(__file__),
        scope='Read-only archived native samples and kinematics; no simulation/controller rerun. Input is known scripted spring-damper, not force estimation. Strict finite sample scope; no uniform safety, realtime or hardware guarantee. Meaningful QP duration counts actual nonpending Track torque only. No3mm causal displacement acceptance is asserted.')
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--baseline',type=Path)
    a=p.parse_args(argv);r=run(a.run,a.out,baseline=a.baseline)
    print(json.dumps({k:r[k] for k in ('passed','native_rows','control_ticks','wall_seconds','episodes','E_guard_dispatch')}))
    return 0 if r['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
