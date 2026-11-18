"""Exact Stage-7 endpoint recovery reproduction and applied paid-rejoin check.

This is an independent component experiment from the audited actual endpoint;
no checkpoint is injected into the uninterrupted enlarged demo. The old case
is available with --policy legacy. All simulation and accounting use native
original-model certificate/batch paths; reference candidate search is private.
"""
from dataclasses import replace,asdict
import argparse,hashlib,json
from pathlib import Path
from time import perf_counter

import numpy as np


def run(source,anchor,out,*,policy='verified_capture',apply=True):
    from .stage8_recovery_anchor import reconstruct_anchor
    from .continuous_demo import (state,write,activate_hand,require_preflight,
        Predictor)
    from .demo_recovery import prepare_recovery,funding_budget,transfer_admission
    from .dual_fast_step import snapshot_signature
    from .dual_supervisor import Mode,ReserveMessage,SettledBalances
    from .demo_runtime import batch_commit,controller_state_hash
    from .demo_supervision import route_ref,route_verifier,preflight_block
    from .recover_reference import RecoverCircularForceController,RecoveryConfig
    from .oracle_physics import integration_state
    out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    (out/'executed_source.py').write_bytes(Path(__file__).read_bytes())
    a=reconstruct_anchor(source,anchor,output=out/'anchor_reconstruction.json')
    sim,base,manager,config,cache=(a[k] for k in ('sim','program','manager','config','cache'))
    config=replace(config,recovery_policy=policy)
    initial=state(sim);created=float(sim.data.time)
    signature=lambda:(snapshot_signature(state(sim)),controller_state_hash(sim.controller),
        manager._last_tick,manager._last_slow_sample,len(manager.events),manager.mode.value,
        tuple(manager.theta_qp),tuple(manager.theta_sw),tuple(manager._queue),
        len(sim.power_observer.rows),repr(vars(sim.power_observer.paid.contact)),
        repr(vars(sim.power_observer.ledger.state)),sim.n_steps,sim.n_control_updates)
    before=signature();prepared,error=prepare_recovery(sim,base,manager,config,cache)
    unchanged=before==signature()
    summary=dict(policy=policy,initial_time_s=created,initial_balances_J=initial.balances,
        source_actual_state_sha256=snapshot_signature(initial),search_left_live_state_unchanged=unchanged,
        prepared=prepared is not None,first_failure=error,scope='independent exact-state component; no state injection into continuous run')
    if not prepared or not unchanged:
        summary.update(passed=False,seconds=perf_counter()-started);write(out/'summary.json',summary);return summary
    detail=prepared['detail'];cert=prepared['cert'];cursor=0;consumed=0
    write(out/'reference_config.json',detail['reference_config'])
    write(out/'plan.json',{k:v for k,v in detail.items() if k not in ('planned_native_log','controller_hashes')})
    np.savez_compressed(out/'planned_native_log.npz',**detail['planned_native_log'])
    np.savez_compressed(out/'verified_trace.npz',**cert.trace)
    planned=detail['planned_native_log'];fn=planned['task_force'][:,2]
    summary.update(reference_config=detail['reference_config'],candidate_trials=detail['candidate_trials'],
        approach_start_s=detail['recovery_start_s'],measured_track_ready_s=detail['track_start_s'],
        plan_native_force_peak_N=float(fn.max()),plan_native_force_cap_N=15.,
        plan_minimum_balances_J=np.min(np.c_[planned['b_E'],planned['B_H']],axis=0),
        common_successor_verified=cert.feasible,common_successor_first_failure=cert.first_failure,
        plan_seconds=detail['seconds'])
    if not apply:
        summary.update(passed=True,applied=False,seconds=perf_counter()-started);write(out/'summary.json',summary);return summary
    activate_hand(sim,prepared['program']);ref=route_ref(cert,0,created,'stage8-paid-recover-plan')
    if not manager.install_continuation(ref,created,snapshot_signature(initial),route_verifier):
        raise RuntimeError('whole recovery route install failed')
    last=None;lastrow=None;funding=[];payments=[];ticks=[];blocks=[];target_ready=False;funded=False;handoff=False
    while consumed<detail['planned_steps']:
        now=float(sim.data.time);s=state(sim);obs=sim.power_observer;obs.sample_contact(now)
        if now>created+1e-9 and manager.mode==Mode.YIELD:
            budget=funding_budget(cert,cursor,s,now)
            td=obs.paid.step(now,manager.mode,manager.terminal_latched,obs.ledger,snapshot_signature(s),budget,
                lambda p:transfer_admission(p,cert,cursor,manager,config,diagnostics=funding))
            if td.full_funding_insufficient:
                error=dict(stage='unexpected_insufficient_funding',time_s=now,reason=td.reason);break
            if td.verification is not None and td.full_funding_verified:
                old=s;cert=td.verification.continuation;cursor=0;s=state(sim)
                ref=route_ref(cert,0,now,'stage8-post-paid-route')
                if not manager.install_continuation(ref,now,snapshot_signature(s),route_verifier):raise RuntimeError('post-paid install failed')
                if td.amount_J:
                    payments.append(dict(time_s=now,delta_J=td.amount_J,before_J=old.balances,
                        after_J=s.balances,contact_active=obs.paid.contact.contact_active,
                        closure_error_J=float(s.balances.sum()-old.balances.sum())))
                target_ready=td.recover_ready;funded=td.full_funding_verified
        if now>created+1e-9:
            if manager.slow_due(now):
                order=manager.reserve.order+1+len(manager._queue);R=cert.remaining_reserves(cursor)
                delay=.002+.001*(order%2)
                manager.schedule_reserve(ReserveMessage(order,now,now,now+delay,*R,ref.identifier),now)
                manager.note_slow_sample(now)
            maxp=0. if last is None else float(last.trace['pH'].max())
            decision=manager.fast_tick(now,SettledBalances(now,*s.balances,maxp),snapshot_signature(s),route_verifier)
            if decision.failure:error=dict(stage='guard',time_s=now,reason=decision.failure);break
        if manager.mode==Mode.YIELD and consumed>=detail['wait_steps']:
            manager.begin_recover(now,snapshot_signature(s),obs.paid.contact,obs.paid.contact.dwell_ready,
                target_ready,funded,ref,route_verifier)
            if manager.mode!=Mode.RECOVER:error=dict(stage='begin_recover',time_s=now,mode=manager.mode.value);break
            d,*_=cert._common._evaluate(s)
            sim.controller=RecoverCircularForceController.from_controller(sim.controller,d,
                config=RecoveryConfig(**detail['reference_config']))
        if manager.mode==Mode.RECOVER and lastrow is not None and lastrow.get('handoff_window_ready') and not handoff:
            manager.complete_recover(now,snapshot_signature(s),True,ref,route_verifier)
            handoff=manager.mode==Mode.TRACK
            if not handoff:error=dict(stage='complete_recover',time_s=now,mode=manager.mode.value);break
        if manager.mode not in (Mode.YIELD,Mode.RECOVER,Mode.TRACK):
            error=dict(stage='unexpected_guard',time_s=now,mode=manager.mode.value);break
        N=min(100,detail['planned_steps']-consumed)
        if manager.mode==Mode.YIELD:N=min(N,1 if consumed==0 else 10,detail['wait_steps']-consumed)
        pre=preflight_block(manager,cert,cursor,N,first_tick_done=True);require_preflight(pre,N)
        if manager.mode!=Mode.YIELD:
            predictor=Predictor(sim,hand=obs.known_hand,normal_time_scale=1.05,
                limits=cert._prefix_replay.limits,config=config)
            for k in range(N):
                if pre.policy_modes[k] not in ('nominal','candidate'):continue
                sp=cert.snapshots[cursor+k];tau=cert.commands[cursor+k]
                predicted=predictor.replay(sp,tau)
                _,upper,_=predictor.local_power_rows(sp,tau,np.array(pre.rows[k]['theta_qp_J']))
                if not predicted.accepted or np.any(upper<-1e-8):
                    error=dict(stage='actual_recovery_zero_QP',time_s=now+.001*k,
                        reasons=predicted.reasons,upper=upper);break
            if error:break
        result=batch_commit(sim,cert,cursor,N,policy_modes=pre.policy_modes,
            pending_commands=cert.commands[cursor:cursor+N])
        for k in range(N):
            row=dict(detail['rows'][consumed+k]);row.update(pre.rows[k]);ticks.append(row)
        lastrow=detail['rows'][consumed+N-1];consumed+=N;manager=pre.manager;cursor+=N
        last=cert.step(cursor-1,cert.snapshots[cursor-1],cert.identity)
        blocks.append(dict(time_s=now,steps=N,seconds=result.seconds))
        ref=route_ref(cert,cursor,float(sim.data.time),'stage8-recovery-successor')
        manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),route_verifier)
    log=sim.power_observer.arrays();np.savez_compressed(out/'physical_log.npz',**log)
    write(out/'ticks.json',ticks);write(out/'events.json',manager.events);write(out/'transfers.json',payments)
    write(out/'funding_audits.json',funding);write(out/'blocks.json',blocks)
    force=log['task_force'][:,2];touch=np.flatnonzero(force>0)
    n=touch[0] if len(touch) else None
    summary.update(passed=error is None and handoff and manager.mode==Mode.TRACK,applied=True,
        first_failure=error,end_time_s=float(sim.data.time),end_mode=manager.mode.value,
        actual_track_handoff_s=next((e['time'] for e in manager.events if e['kind']=='verified_recover_handoff_track'),None),
        actual_final_balances_J=state(sim).balances,
        actual_minimum_balances_J=np.min(np.c_[log['b_E'],log['B_H']],axis=0),
        actual_force_peak_N=float(force.max()),first_touch_s=None if n is None else float(log['t'][n]),
        first_touch_normal_velocity_m_s=None if n is None else float(log['task_velocity'][n,2]),
        torque_peak_Nm=np.max(abs(log['tau_a']),axis=0),
        applied_joint_slew_peak_Nm_s=np.max(abs(np.diff(np.vstack([initial.previous,log['tau_a']]),axis=0))/.001,axis=0),
        ledger_closure_max_J=float(abs(log['ledger_error']).max()),transferred_J=sum(x['delta_J'] for x in payments),
        payment_count=len(payments),payment_in_contact_count=sum(x['contact_active'] for x in payments),
        jump_closure_max_J=max([abs(x['closure_error_J']) for x in payments],default=0.),
        native_steps=len(log['t']),seconds=perf_counter()-started)
    # Native torque is held for four substeps. Slew is a fast-step bound.
    summary['applied_joint_slew_peak_Nm_s']=np.max(abs(np.diff(np.vstack([initial.previous,log['tau_a'][::4]]),axis=0))/.001,axis=0)
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',default='results/stage7_conformance_20261118/continuous_guard_ordered')
    p.add_argument('--anchor',default='results/stage8_recovery_circle_20261118/recovery_baseline/actual_end_anchor.npz')
    p.add_argument('--policy',choices=('legacy','verified_capture'),default='verified_capture')
    p.add_argument('--plan-only',action='store_true');p.add_argument('--out',required=True);a=p.parse_args(argv)
    r=run(a.source,a.anchor,a.out,policy=a.policy,apply=not a.plan_only)
    print(json.dumps({k:r.get(k) for k in ('passed','prepared','first_failure','search_left_live_state_unchanged',
        'reference_config','plan_native_force_peak_N','actual_force_peak_N','first_touch_s',
        'first_touch_normal_velocity_m_s','actual_track_handoff_s','transferred_J',
        'actual_minimum_balances_J','ledger_closure_max_J','seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
