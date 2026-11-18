"""Causal replay of the enlarged fixture's first rejected joint stopping tail.

No policy, geometry, limits, banks or accepted histories are changed. Only the
unissued candidate and chosen common Brake family are independently replayed.
"""
from dataclasses import replace
import argparse,hashlib,json
from pathlib import Path
from time import perf_counter
import numpy as np


def diagnose(source,out):
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .oracle_physics import HumanPort,integration_state
    from .dual_fast_step import FastSnapshot,snapshot_signature
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .continuous_demo import DemoConfig,physical_nominal,plan_prefix,ContinuationCache,state,write
    from .demo_runtime import RuntimeContactLedger
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .dual_ledger import LedgerConfig
    from .demo_hands import CompositeHand
    from .dual_candidate_qp import advance_shaping
    from .stage7_failure_probe import history_computes_nominal
    source,out=Path(source),Path(out);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    (out/'executed_source.py').write_bytes(Path(__file__).read_bytes())
    read=lambda n:json.loads((source/n).read_text())
    config=DemoConfig(**read('config.json')['config']);rows=read('ticks.json');events=read('events.json')
    attempt=next(r for r in read('attempts.json') if r['reason']=='proposal_rejected_stored_fallback')
    target=attempt['time_s'];expected=attempt['detail']
    program=CompositeHand.from_dict(read('entry_Yield.json')['without_secondary'])
    with np.load(source/'physical_log.npz') as z:
        log={k:z[k].copy() for k in ('t','q','qvel','tau_a','ctrl','human_force','E_c_start','B_H_start')}
    entry=HybridSnapshot.load(source/'initial.npz');sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous
    sim.power_observer=None;port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
    ix=int(np.argmin(abs(log['t']-target)));cursor=0;max_error=0.
    if abs(log['t'][ix]-target)>1e-9:raise ValueError('actual target not archived')
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal max_error
            row=rows[cursor//4];previous=entry.previous if cursor==0 else log['tau_a'][cursor-1]
            snapshot=FastSnapshot(integration_state(sim.model,data),float(log['E_c_start'][cursor]),
                float(log['B_H_start'][cursor]),1.,1.+config.b_E0_J,config.H_cap_J,previous.copy())
            if history_computes_nominal(row):
                held=sim.controller;sim.controller=self.original
                try:request,controller=physical_nominal(sim,snapshot,common)
                finally:sim.controller=held
                self.original=controller
                error=float(abs(request-np.asarray(row['requested_Nm'])).max());max_error=max(max_error,error)
                if error>1e-10:raise RuntimeError(f'request differs at {data.time}: {error}')
                self.original.filter_intervened=bool(np.max(abs(log['tau_a'][cursor]-request))>1e-10)
            self.tau_cmd=log['ctrl'][cursor].copy();return self.tau_cmd.copy()
        def observe(self,model,data,t):self.original.observe(model,data,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held
    sim.disturbance=lambda t,d:port.apply(d,log['human_force'][cursor],np.zeros(sim.model.nv))
    for cursor in range(ix):
        if not np.array_equal(sim.data.qpos,log['q'][cursor]) or not np.array_equal(sim.data.qvel,log['qvel'][cursor]):
            raise RuntimeError('actual native bitwise mismatch '+str(sim.data.time))
        sim.advance(1)
    if not np.array_equal(sim.data.qpos,log['q'][ix]) or not np.array_equal(sim.data.qvel,log['qvel'][ix]):
        raise RuntimeError('actual source boundary mismatch')
    sim.controller=held.original
    snapshot=FastSnapshot(integration_state(sim.model,sim.data),float(log['E_c_start'][ix]),
        float(log['B_H_start'][ix]),1.,1.+config.b_E0_J,config.H_cap_J,log['tau_a'][ix-1].copy())
    HybridSnapshot.capture(sim,snapshot.E_c,snapshot.previous,np.zeros(sim.model.nv)).save(out/'actual_source_anchor.npz',B_H=snapshot.B_H)
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J))
    obs=RuntimeContactLedger(sim,LedgerConfig(snapshot.E_c,1.,snapshot.B_H,snapshot.E_cap,snapshot.H_cap),paid,program,carry_previous_known=True)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    r=rows[ix//4];raw=np.asarray(r['raw_theta_J']);shaped=np.asarray(r['theta_qp_J']);order=r['reserve_order'];queue=[]
    for event in events:
        if event['kind']!='reserve_scheduled' or event['time']>target+1e-9 or event['available_at']<=target+1e-9:continue
        packet=next((e for e in events if e['kind']=='reserve_received' and e['order']==event['order']),None)
        if packet is None:raise RuntimeError('known queued packet missing receipt')
        queue.append(dict(order=event['order'],available_at=event['available_at'],raw=packet['theta_sw_J']))
    count=10;theta=[];raws=[]
    for k in range(count):
        t=target+.001*k
        for packet in sorted(queue,key=lambda p:(p['available_at'],p['order'])):
            if packet['available_at']<=t+1e-9 and packet['order']>order:
                raw=np.asarray(packet['raw']);order=packet['order']
        if k:shaped=advance_shaping(shaped,raw,np.array([config.gamma_E_J_s,config.gamma_H_J_s]),.001)
        theta.append(shaped.copy());raws.append(raw.copy())
    planned,error=plan_prefix(sim,program,count,theta,config,raw_thresholds=raws)
    if error:raise RuntimeError('candidate prefix differs '+str(error))
    captured=[];original=CommonBrakeRollout.plan
    def capture(checker,*args,**kw):
        result=original(checker,*args,**kw);captured.append((checker,result));return result
    CommonBrakeRollout.plan=capture
    try:built,error=ContinuationCache().build(sim,program,planned['commands'],config)
    finally:CommonBrakeRollout.plan=original
    write(out/'candidate_rows.json',planned['rows']);np.savez_compressed(out/'candidate_commands.npz',commands=planned['commands'])
    results=[]
    for i,(checker,result) in enumerate(captured):
        np.savez_compressed(out/f'tail_{i:02d}_native_trace.npz',**result.trace)
        np.savez_compressed(out/f'tail_{i:02d}_commands.npz',commands=result.commands,requested=result.requested_commands)
        speed=np.max(abs(result.trace['v']),axis=1);tau=result.trace['tau_a'];dt=checker.model.opt.timestep
        initial=result.snapshots[0];d,*_=checker._evaluate(initial)
        initial_q,initial_v,initial_a=d.qpos.copy(),d.qvel.copy(),d.qacc.copy()
        final=result.snapshots[-1];df,*_=checker._evaluate(final)
        fast=result.trace['tau_a'][::4];request=np.asarray(result.requested_commands)
        process=np.max(abs(request-np.asarray(result.commands)),axis=1)
        j=int(np.argmax(process));worst_joint=int(np.argmax(abs(df.qvel)))
        summary=dict(feasible=result.feasible,first_failure=result.first_failure,metadata=result.metadata,
            source_time_s=float(initial.state[0]),source_snapshot_sha256=snapshot_signature(initial),
            initial_q=initial_q,initial_v=initial_v,initial_a=initial_a,final_q=df.qpos.copy(),final_v=df.qvel.copy(),
            final_joint_speed_max_rad_s=float(abs(df.qvel).max()),limiting_joint_0based=worst_joint,
            stopped_handoff_limit_rad_s=checker.config.joint_stop_speed_rad_s,
            maximum_native_joint_speed_rad_s=float(speed.max()),minimum_balances_J=result.trace['balances'].min(axis=0),
            maximum_native_force_N=float(result.trace['Fn'].max()),max_processing_gap_Nm=float(process.max()),
            max_processing_time_s=float(initial.state[0]+.001*j),max_processing_joint_0based=int(np.argmax(abs(request[j]-result.commands[j]))),
            max_fast_slew_Nm_s=np.max(abs(np.diff(np.vstack([initial.previous,fast]),axis=0))/.001,axis=0),
            final_point_force_N=checker.hand(float(df.time),*checker.replay.port.sample(df,np.zeros(3))[:2]),
            seconds=result.seconds)
        results.append(summary)
    write(out/'tail_summaries.json',results)
    # Actual stored continuation was dispatched, not the rejected future tail.
    actual_yield=read('entry_Yield.json')['time_s'];actual_slice=(log['t']>=target-1e-9)&(log['t']<actual_yield-1e-9)
    k=int(np.argmin(abs(log['t']-actual_yield)))
    summary=dict(source=str(source),actual_source_time_s=target,native_history_steps=ix,
        native_q_v_bitwise_match=True,requested_torque_max_error_Nm=max_error,
        initial_actual_banks_J=snapshot.balances,raw_switching_threshold_J=r['raw_theta_J'],
        shaped_threshold_J=r['theta_qp_J'],raw_guard_margins_J=snapshot.balances-np.asarray(r['raw_theta_J']),
        known_queued_packets=queue,planned_candidate_steps=len(planned['commands']),
        planned_native_prefix_valid=all(r['native_prefix_valid'] for r in planned['rows']),
        candidate_solver_statuses=[r['qp_status'] for r in planned['rows']],
        candidate_peak_QP_correction_Nm=max(r['qp_delta_peak_Nm'] for r in planned['rows']),
        reproduced_joint_failure=error,exact_failure_matches=error==expected,
        tail_results=results,actual_stored_suffix_yield_entry_s=actual_yield,
        actual_stored_suffix_entry_joint_speed_rad_s=float(np.max(abs(log['qvel'][k]))),
        actual_source_unchanged=snapshot_signature(state(sim))==snapshot_signature(snapshot),
        inference='The chosen 80 ms inverse-dynamics/slew-limited Brake family misses its .03 rad/s handoff membership from the rejected successor. This does not prove physical impossibility or absence of another admissible policy.',
        scope='causal actual history then unissued candidate/backup replay; no changed controller, force, geometry, cap or account',
        seconds=perf_counter()-began)
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',required=True);p.add_argument('--out',required=True);a=p.parse_args(argv)
    r=diagnose(a.source,a.out)
    print(json.dumps({k:r[k] for k in ('actual_source_time_s','native_q_v_bitwise_match','requested_torque_max_error_Nm',
        'planned_native_prefix_valid','reproduced_joint_failure','exact_failure_matches','actual_source_unchanged','seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
