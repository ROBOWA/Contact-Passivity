"""Exact late-source replay and old/new dispatch on identical verified torques.

Only archived past commands/forces/payments reconstruct the source.  Actual
Recover controller entry is reconstructed at its recorded clock, retaining
that controller through Track.  No anchor is inserted into a full run.
"""
import argparse
from dataclasses import replace
import json
from pathlib import Path
from time import perf_counter

import numpy as np


def run(source,anchor,out):
    from .energy_state import HybridSnapshot
    from .circular_reference import make_circle_sim
    from .stage9_study import RoundsConfig,candidate_dispatch_mode
    from .recover_reference import RecoverCircularForceController,RecoveryConfig as RefConfig
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .continuous_demo import physical_nominal,plan_prefix,ContinuationCache,state,write,controller_energy_cap,private_clone
    from .dual_fast_step import FastSnapshot,snapshot_signature
    from .dual_ledger import DualLedger,LedgerConfig
    from .oracle_physics import HumanPort,integration_state
    from .demo_hands import CompositeHand
    from .demo_runtime import RuntimeContactLedger,controller_state_hash,batch_commit,BatchRejected
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .stage7_failure_probe import history_computes_nominal

    source,anchor,out=Path(source),Path(anchor),Path(out);out.mkdir(parents=True,exist_ok=False)
    began=perf_counter();read=lambda name:json.loads((source/name).read_text())
    cfg=RoundsConfig(**read('config.json')['config']);rows=read('ticks.json');events=read('events.json')
    transfers=read('transfers.json');recovery=read('recovery_plan_0.json')
    program=CompositeHand.from_dict(read('entry_Yield.json')['actual_program'])
    recover_at=next(e['time'] for e in events if e['kind']=='verified_recover_started')
    entry=HybridSnapshot.load(anchor/'actual_source_anchor.npz')
    with np.load(anchor/'actual_source_anchor.npz') as z:BH=float(z['B_H'])
    with np.load(source/'physical_log.npz') as z:
        log={k:z[k].copy() for k in ('t','q','qvel','tau_a','ctrl','human_force','P_a','p_H','E_c','B_H')}
    start=int(np.argmin(abs(log['t']-entry.plant[0])));target=float(read('summary.json')['end_time_s'])
    sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous;sim.power_observer=None
    ledger=DualLedger(LedgerConfig(float(entry.energy),1.,BH,controller_energy_cap(cfg),cfg.H_cap_J))
    port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=cfg.yield_s))
    cursor=start;ti=next((i for i,j in enumerate(transfers) if j['time_s']>=float(sim.data.time)-1e-9),len(transfers))
    recovered=False;max_request=0.;max_power_error=0.;jump_count=0
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal recovered,max_request
            row=rows[cursor//4];previous=entry.previous if cursor==start else log['tau_a'][cursor-1]
            snap=FastSnapshot(integration_state(sim.model,data),ledger.state.E_c,ledger.state.B_H,
                1.,controller_energy_cap(cfg),cfg.H_cap_J,previous.copy())
            if not recovered and abs(float(data.time)-recover_at)<1e-8:
                d,*_=common._evaluate(snap)
                self.original=RecoverCircularForceController.from_controller(self.original,d,
                    config=RefConfig(**recovery['reference_config']));recovered=True
            if history_computes_nominal(row):
                held=sim.controller;sim.controller=self.original
                try:request,controller=physical_nominal(sim,snap,common)
                finally:sim.controller=held
                self.original=controller
                error=float(abs(request-np.asarray(row['requested_Nm'])).max());max_request=max(max_request,error)
                if error>1e-10:raise RuntimeError(f'causal request mismatch {data.time}: {error}')
                self.original.filter_intervened=bool(np.max(abs(log['tau_a'][cursor]-request))>1e-10)
            self.tau_cmd=log['ctrl'][cursor].copy();return self.tau_cmd.copy()
        def observe(self,model,data,t):self.original.observe(model,data,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held
    sim.disturbance=lambda t,d:port.apply(d,log['human_force'][cursor],np.zeros(sim.model.nv))
    for cursor in range(start,len(log['t'])):
        now=float(sim.data.time)
        while ti<len(transfers) and transfers[ti]['time_s']<=now+1e-9:
            jump=transfers[ti]
            np.testing.assert_array_equal(ledger.state.b_E,jump['before_J'][0])
            np.testing.assert_array_equal(ledger.state.B_H,jump['before_J'][1])
            ledger.paid_refill(float(jump['delta_J']));ti+=1;jump_count+=1
        if not np.array_equal(sim.data.qpos,log['q'][cursor]) or not np.array_equal(sim.data.qvel,log['qvel'][cursor]):
            raise RuntimeError(f'causal q/v bitwise mismatch {now}')
        sim.advance(1)
        np.testing.assert_array_equal(sim.data.qfrc_actuator,log['tau_a'][cursor])
        max_power_error=max(max_power_error,abs(float(sim.data.qfrc_actuator@log['qvel'][cursor])-log['P_a'][cursor]))
        ledger.settle(sim.model.opt.timestep,P_a=float(log['P_a'][cursor]),p_H=float(log['p_H'][cursor]))
        if ledger.state.E_c!=log['E_c'][cursor] or ledger.state.B_H!=log['B_H'][cursor]:
            raise RuntimeError('post-settlement ledger not bitwise')
        if (cursor-start)%40000==0:print('LATE_CAUSAL_NATIVE',cursor-start,float(sim.data.time),flush=True)
    sim.controller=held.original
    if abs(float(sim.data.time)-target)>1e-9:raise RuntimeError('source end clock differs')
    snap=FastSnapshot(integration_state(sim.model,sim.data),ledger.state.E_c,ledger.state.B_H,
        1.,controller_energy_cap(cfg),cfg.H_cap_J,log['tau_a'][-1].copy())
    HybridSnapshot.capture(sim,snap.E_c,snap.previous,np.zeros(sim.model.nv)).save(out/'actual_late_source.npz',B_H=snap.B_H,E_min=1.,E_cap=snap.E_cap,H_cap=snap.H_cap)
    write(out/'reconstruction.json',dict(source=str(source),anchor=str(anchor),
        source_time_s=target,source_snapshot_sha256=snapshot_signature(snap),
        source_controller_sha256=controller_state_hash(sim.controller),
        source_controller_type=type(sim.controller).__name__,recovery_reconstructed=recovered,
        recover_at_s=recover_at,native_history_steps=len(log['t'])-start,
        actual_paid_jumps_replayed=jump_count,q_v_applied_torque_direct_ledger_bitwise=True,
        nominal_request_max_error_Nm=max_request,power_crosscheck_max_error_W=max_power_error,
        final_ledger_closure_J=ledger.closure(),source_banks_J=snap.balances,
        reconstruction_wall_seconds=perf_counter()-began,
        scope='archived past commands/forces/payments only; actual controller Recover entry reconstructed; no future plant oracle'))
    observer=RuntimeContactLedger(sim,LedgerConfig(snap.E_c,1.,snap.B_H,snap.E_cap,snap.H_cap),
        PaidRecovery(PaidConfig()),program,carry_previous_known=True)
    sim.power_observer=observer;sim.disturbance=observer.human.apply
    shaping=next(e for e in reversed(events) if e['kind']=='shaping_step' and abs(e['time']-target)<1e-8)
    theta=np.asarray(shaping['bounded_J']);raw=np.asarray(shaping['raw_J'])
    # First two ticks precede the known next packet at87.702. No unknown future
    # payload or realized future plant quantity enters these candidate rows.
    count=2;planned,error=plan_prefix(sim,program,count,[theta.copy() for _ in range(count)],cfg,
        raw_thresholds=[raw.copy() for _ in range(count)])
    if error:raise RuntimeError('late candidate failed: '+str(error))
    write(out/'candidate_rows.json',planned['rows']);np.savez_compressed(out/'candidate_commands.npz',commands=planned['commands'])
    print('EXACT_LATE_ROWS',[(r['t_s'],r['qp_status'],r['qp_delta_peak_Nm']) for r in planned['rows']],flush=True)
    built,error=ContinuationCache().build(sim,program,planned['commands'],cfg)
    if error:raise RuntimeError('candidate tail not verified: '+str(error))
    cert=built['cert'];sim.power_observer.known_hand=built['program'];sim.power_observer.human.force_fn=built['program']
    old_modes=['candidate' if r['qp_delta_peak_Nm']>1e-8 else 'nominal' for r in planned['rows']]
    new_modes=[candidate_dispatch_mode(r) for r in planned['rows']]
    before=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),len(observer.rows))
    old_error=None
    old_trial=private_clone(sim,built['program'])
    try:batch_commit(old_trial,cert,0,count,policy_modes=old_modes,pending_commands=cert.commands[:count])
    except BatchRejected as exc:old_error=str(exc)
    after=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),len(observer.rows))
    actual=private_clone(sim,built['program'])
    result=batch_commit(actual,cert,0,count,policy_modes=new_modes,pending_commands=cert.commands[:count])
    summary=dict(source=str(source),anchor=str(anchor),source_time_s=target,
        source_snapshot_sha256=snapshot_signature(snap),source_controller_sha256=before[1],
        source_controller_type=type(sim.controller).__name__,recovery_reconstructed=recovered,
        recover_at_s=recover_at,past_native_steps=len(log['t'])-start,past_paid_jumps=jump_count,
        q_v_actual_torque_and_direct_ledger_bitwise=True,request_max_error_Nm=max_request,
        power_crosscheck_max_error_W=max_power_error,source_banks_J=snap.balances,
        theta_J=theta,raw_J=raw,planned_rows=[dict(time_s=r['t_s'],status=r['qp_status'],delta_Nm=r['qp_delta_peak_Nm']) for r in planned['rows']],
        old_dispatch_modes=old_modes,new_dispatch_modes=new_modes,old_dispatch_error=old_error,
        source_not_mutated=before==after,old_dispatch_passes_before_next_packet=old_error is None,new_dispatch_native_steps=result.native_steps,
        new_dispatch_matches_same_certificate=snapshot_signature(state(actual))==snapshot_signature(cert.snapshots[count]),
        wall_seconds=perf_counter()-began,
        scope='two exact current-packet ticks before next queued delivery; same unchanged candidate/certificate; only dispatch classification differs')
    write(out/'summary.json',summary);print(json.dumps(summary,default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x)),flush=True)
    return summary


def resume(source,saved,out):
    """Inspect the full queued-packet block from an already exact late anchor."""
    from .energy_state import HybridSnapshot
    from .circular_reference import make_circle_sim
    from .stage9_study import RoundsConfig,candidate_dispatch_mode
    from .continuous_demo import plan_prefix,ContinuationCache,state,write,controller_energy_cap,private_clone,physical_nominal,advance_private
    from .dual_fast_step import snapshot_signature
    from .dual_fast_step import FastReplay
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .compliant_yield import apply_torque_limits
    from .dual_ledger import LedgerConfig
    from .demo_hands import CompositeHand
    from .demo_runtime import RuntimeContactLedger,batch_commit,BatchRejected,controller_state_hash
    from .paid_recovery import PaidRecovery
    from .dual_candidate_qp import advance_shaping
    source,saved,out=Path(source),Path(saved),Path(out);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    read=lambda name:json.loads((source/name).read_text())
    cfg=RoundsConfig(**read('config.json')['config']);events=read('events.json')
    entry=HybridSnapshot.load(saved/'actual_late_source.npz')
    with np.load(saved/'actual_late_source.npz') as z:BH=float(z['B_H'])
    sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous
    program=CompositeHand.from_dict(read('entry_Yield.json')['actual_program'])
    obs=RuntimeContactLedger(sim,LedgerConfig(float(entry.energy),1.,BH,controller_energy_cap(cfg),cfg.H_cap_J),
        PaidRecovery(),program,carry_previous_known=True)
    sim.power_observer=obs;sim.disturbance=obs.human.apply;now=float(sim.data.time)
    shaping=next(e for e in reversed(events) if e['kind']=='shaping_step' and abs(e['time']-now)<1e-8)
    raw=np.asarray(shaping['raw_J']);theta=np.asarray(shaping['bounded_J'])
    # The packet sampled at the actual source describes the previously accepted
    # prefix's exact remaining fixed tail. Rebuilding that same native suffix
    # from its identical boundary recovers its paired payload, not future truth.
    tail,error=ContinuationCache().build(sim,program,np.empty((0,7)),cfg)
    if error:raise RuntimeError('actual-source backup regeneration failed: '+str(error))
    R=tail['cert'].remaining_reserves(0)
    scheduled=[e for e in events if e['kind']=='reserve_scheduled' and abs(e['time']-now)<1e-8]
    if len(scheduled)!=1:raise ValueError('one current-source scheduled packet required')
    packet=scheduled[0];newraw=R+np.array([cfg.eta_E_J,cfg.eta_H_J])
    history=read('brake_search.json');previous=next(h for h in reversed(history) if h['time_s']<now-1e-8 and h.get('selected_duration_s') is not None)
    if previous['configuration_sha256']!=tail['cert'].identity.configuration_sha256:
        raise ValueError('regenerated tail configuration differs from actual prior certificate')
    thetas=[];raws=[]
    for k in range(10):
        t=now+.001*k
        if t>=packet['available_at']-1e-9:raw=newraw
        if k:theta=advance_shaping(theta,raw,np.array([cfg.gamma_E_J_s,cfg.gamma_H_J_s]),.001)
        thetas.append(theta.copy());raws.append(raw.copy())
    planned,error=plan_prefix(sim,program,10,thetas,cfg,raw_thresholds=raws)
    if error:raise RuntimeError('full planned block failed: '+str(error))
    write(out/'candidate_rows.json',planned['rows']);np.savez_compressed(out/'candidate_commands.npz',commands=planned['commands'])
    print('REGENERATED_PACKET',packet['order'],newraw.tolist(),flush=True)
    print('FULL_LATE_ROWS',[(r['t_s'],r['qp_status'],r['qp_delta_peak_Nm']) for r in planned['rows']],flush=True)
    built,error=ContinuationCache().build(sim,program,planned['commands'],cfg)
    if error:raise RuntimeError('full block terminal gate failed: '+str(error))
    cert=built['cert'];obs.known_hand=built['program'];obs.human.force_fn=built['program']
    old=['candidate' if r['qp_delta_peak_Nm']>1e-8 else 'nominal' for r in planned['rows']]
    new=[candidate_dispatch_mode(r) for r in planned['rows']];count=len(old)
    np.savez_compressed(out/'certified_commands.npz',commands=cert.commands)
    # Compare causal nominal requests on the processed certificate path with
    # those formed on the original raw-QP private path. Advancing after the
    # first nominal mismatch below is diagnostic only, never a repaired QP.
    branch=private_clone(sim,built['program']);raw_branch=private_clone(sim,program)
    branch_common=CommonBrakeRollout(branch,hand=built['program'],config=BrakeConfig(yield_duration_s=cfg.yield_s))
    raw_common=CommonBrakeRollout(raw_branch,hand=program,config=BrakeConfig(yield_duration_s=cfg.yield_s))
    raw_truth=FastReplay(raw_branch,hand=program,sim_truth=True,limits=cert._prefix_replay.limits)
    causal=[]
    for k,row in enumerate(planned['rows']):
        sp=state(branch);rsp=state(raw_branch)
        request,ctrl=physical_nominal(branch,sp,branch_common)
        raw_request,raw_ctrl=physical_nominal(raw_branch,rsp,raw_common)
        np.testing.assert_array_equal(raw_request,row['requested_Nm'])
        limited=apply_torque_limits(request,sp.previous,branch.arm.torque_limit,
            np.asarray(cert._prefix_replay.limits.slew_Nm_s),.001)
        causal.append(dict(index=k,time_s=row['t_s'],QP_status=row['qp_status'],
            raw_to_certified_torque_max_Nm=float(abs(planned['commands'][k]-cert.commands[k]).max()),
            actual_vs_raw_q_max_rad=float(abs(branch.data.qpos-raw_branch.data.qpos).max()),
            actual_vs_raw_v_max_rad_s=float(abs(branch.data.qvel-raw_branch.data.qvel).max()),
            controller_matches_raw_planned_hash=controller_state_hash(branch.controller)==planned['controller_hashes'][k],
            actual_vs_raw_nominal_request_max_Nm=float(abs(request-raw_request).max()),
            actual_processed_nominal_vs_certified_max_Nm=float(abs(limited-cert.commands[k]).max()),
            new_dispatch_mode=new[k],nominal_mode_would_reject=new[k]=='nominal' and not np.allclose(limited,cert.commands[k],atol=1e-10,rtol=0)))
        ctrl.filter_intervened=bool(np.max(abs(cert.commands[k]-request))>1e-10)
        advance_private(branch,cert.commands[k],cert.step(k,sp,cert.identity),ctrl)
        raw_ctrl.filter_intervened=bool(np.max(abs(planned['commands'][k]-raw_request))>1e-10)
        raw_result=raw_truth.replay(rsp,planned['commands'][k])
        if not raw_result.accepted:raise RuntimeError('raw diagnostic native path rejected')
        advance_private(raw_branch,planned['commands'][k],raw_result,raw_ctrl)
    write(out/'causal_realization.json',causal)
    print('CAUSAL_REALIZATION',causal,flush=True)
    before=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),len(obs.rows))
    old_error=None
    try:batch_commit(sim,cert,0,count,policy_modes=old,pending_commands=cert.commands[:count])
    except BatchRejected as exc:old_error=str(exc)
    after=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),len(obs.rows))
    actual=private_clone(sim,built['program'])
    new_error=None;applied=None
    try:applied=batch_commit(actual,cert,0,count,policy_modes=new,pending_commands=cert.commands[:count])
    except BatchRejected as exc:new_error=str(exc)
    result=dict(source=str(source),exact_saved_source=str(saved/'actual_late_source.npz'),source_time_s=now,
        source_snapshot_sha256=snapshot_signature(state(sim)),source_controller_sha256=before[1],
        source_controller_type=type(sim.controller).__name__,source_banks_J=state(sim).balances,
        packet=dict(order=packet['order'],available_at=packet['available_at'],R_J=R,raw_J=newraw,
            same_previous_certificate_configuration=True,selected_brake_duration_s=tail['selected_brake_duration_s']),
        rows=[dict(time_s=r['t_s'],status=r['qp_status'],delta_Nm=r['qp_delta_peak_Nm']) for r in planned['rows']],
        stop_before_raw_guard=planned.get('stop_before_raw_guard'),old_dispatch_modes=old,new_dispatch_modes=new,
        old_dispatch_error=old_error,new_dispatch_error=new_error,old_atomic_no_mutation=before==after,
        new_native_steps=0 if applied is None else applied.native_steps,
        new_matches_same_certificate=False if applied is None else snapshot_signature(state(actual))==snapshot_signature(cert.snapshots[count]),
        causal_realization=causal,classification_fix_alone_resolves=new_error is None,
        wall_seconds=perf_counter()-began,
        scope='actual same native source and same verified torques; only dispatch classification differs')
    write(out/'summary.json',result);print(json.dumps(result,default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x)),flush=True)
    return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,required=True)
    p.add_argument('--anchor',type=Path);p.add_argument('--resume-source',type=Path)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv)
    if a.resume_source:resume(a.source,a.resume_source,a.out)
    elif a.anchor:run(a.source,a.anchor,a.out)
    else:p.error('--anchor or --resume-source required')


if __name__=='__main__':main()
