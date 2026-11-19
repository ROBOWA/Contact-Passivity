"""Causal replay of the expanded-capacity 200 mm first stopping-tail boundary.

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
    from .continuous_demo import DemoConfig,physical_nominal,plan_prefix,ContinuationCache,state,write,controller_energy_cap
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
    energy_cap=controller_energy_cap(config)
    (out/'config.json').write_bytes((source/'config.json').read_bytes())
    attempt=next(r for r in read('attempts.json') if r['reason']=='proposal_rejected_stored_fallback')
    target=attempt['time_s'];expected=attempt['detail']
    program=CompositeHand.from_dict(read('entry_Yield.json')['without_secondary'])
    write(out/'known_main_program.json',program.to_dict())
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
                float(log['B_H_start'][cursor]),1.,energy_cap,config.H_cap_J,previous.copy())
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
        float(log['B_H_start'][ix]),1.,energy_cap,config.H_cap_J,log['tau_a'][ix-1].copy())
    HybridSnapshot.capture(sim,snapshot.E_c,snapshot.previous,np.zeros(sim.model.nv)).save(out/'actual_source_anchor.npz',B_H=snapshot.B_H,E_min=snapshot.E_min,E_cap=snapshot.E_cap,H_cap=snapshot.H_cap)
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
    end=state(planned['branch'])
    HybridSnapshot.capture(planned['branch'],end.E_c,end.previous,np.zeros(sim.model.nv)).save(
        out/'unissued_prefix_successor.npz',B_H=end.B_H,E_min=end.E_min,E_cap=end.E_cap,H_cap=end.H_cap)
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
        inference='The declared joint-quintic duration family has no verified complete continuation from this rejected successor. The precise first physical/membership violation is retained for every candidate; failure of this family does not prove physical impossibility or absence of another admissible policy.',
        scope='causal actual history then unissued candidate/backup replay; no changed controller, force, geometry, cap or account',
        seconds=perf_counter()-began)
    write(out/'summary.json',summary);return summary



def short_family(anchor,out):
    """Test only the authorized short durations after the original five."""
    from .energy_state import HybridSnapshot
    from .circular_reference import make_circle_sim
    from .demo_hands import CompositeHand
    from .continuous_demo import DemoConfig,ContinuationCache,state,write,controller_energy_cap
    from .demo_runtime import RuntimeContactLedger,controller_state_hash
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .dual_ledger import LedgerConfig
    from .dual_fast_step import snapshot_signature
    from .common_brake import CommonBrakeRollout
    from .recover_reference import tcp_kinematics
    anchor,out=Path(anchor),Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    (out/'executed_source.py').write_bytes(Path(__file__).read_bytes())
    prior=json.loads((anchor/'summary.json').read_text())
    if not (prior['native_q_v_bitwise_match'] and prior['requested_torque_max_error_Nm']==0 and prior['exact_failure_matches']):
        raise ValueError('exact audited original boundary required')
    config=DemoConfig(**json.loads((anchor/'config.json').read_text())['config'])
    config=replace(config,brake_durations_s=(.08,.12,.16,.24,.32,.06,.04,.02))
    saved=HybridSnapshot.load(anchor/'actual_source_anchor.npz');sim=saved.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:]=saved.previous
    base=CompositeHand.from_dict(json.loads((anchor/'known_main_program.json').read_text()))
    with np.load(anchor/'actual_source_anchor.npz') as z:BH=float(z['B_H'])
    obs=RuntimeContactLedger(sim,LedgerConfig(float(saved.energy),1.,BH,controller_energy_cap(config),config.H_cap_J),
        PaidRecovery(PaidConfig()),base,carry_previous_known=True)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    with np.load(anchor/'candidate_commands.npz') as z:commands=z['commands'].copy()
    before=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,len(obs.rows),repr(vars(obs.paid)))
    original=CommonBrakeRollout.plan;captured=[]
    def capture(checker,*args,**kwargs):
        result=original(checker,*args,**kwargs);captured.append((checker,result));return result
    CommonBrakeRollout.plan=capture
    try:built,error=ContinuationCache().build(sim,base,commands,config)
    finally:CommonBrakeRollout.plan=original
    trials=[]
    for j,(checker,result) in enumerate(captured):
        d,*_=checker._evaluate(result.snapshots[0]);jet=tcp_kinematics(checker.model,d,checker.replay.tcp)
        cfg=checker.config
        np.savez_compressed(out/f'trial_{j:02d}_T{round(cfg.brake_duration_s*1000):03d}_trace.npz',**result.trace)
        np.savez_compressed(out/f'trial_{j:02d}_T{round(cfg.brake_duration_s*1000):03d}_commands.npz',commands=result.commands,requested=result.requested_commands)
        wanted=np.asarray(result.requested_commands);actual=np.asarray(result.commands)
        rows=dict(index=j,duration_s=cfg.brake_duration_s,yield_duration_s=cfg.yield_duration_s,
            feasible=result.feasible,first_failure=result.first_failure,metadata=result.metadata,
            tool_initial_x=jet[0],tool_initial_v=jet[1],tool_initial_a=jet[2],
            initial_previous_tau=result.snapshots[0].previous,
            force_range_N=[float(result.trace['Fn'].min()),float(result.trace['Fn'].max())],
            maximum_tool_speed_m_s=float(np.linalg.norm(result.trace['tool_v'],axis=1).max()),
            max_torque_processing_gap_Nm=float(abs(wanted-actual).max()),
            minimum_banks_J=result.trace['balances'].min(axis=0),seconds=result.seconds)
        trials.append(rows)
    after=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,len(obs.rows),repr(vars(obs.paid)))
    summary=dict(causal_anchor=str(anchor),source_time_s=float(sim.data.time),actual_cap_Ec_J=controller_energy_cap(config),
        source_banks_J=state(sim).balances,feasible=built is not None,first_failure=error,
        duration_family_s=config.brake_durations_s,actual_source_unchanged=before==after,
        captured_trial_results=trials,scope='original ten unissued candidate commands plus full native joint continuation; no cap/physical limit/controller changes',seconds=perf_counter()-started)
    if built:
        cert=built['cert'];y=cert.trace['phase']=='Yield'
        np.savez_compressed(out/'selected_full_certificate_trace.npz',**cert.trace)
        np.savez_compressed(out/'selected_full_certificate_commands.npz',commands=cert.commands,requested=cert.requested_commands)
        write(out/'selected_force_program.json',built['program'].to_dict())
        summary.update(selected_duration_s=built['selected_brake_duration_s'],brake_candidate_trials=built['brake_candidate_trials'],
            minimum_banks_J=cert.trace['balances'].min(axis=0),paired_reserves_J=cert.remaining_reserves(0),
            maximum_force_N=float(cert.trace['Fn'].max()),maximum_tool_speed_m_s=float(np.linalg.norm(cert.trace['tool_v'],axis=1).max()),
            max_positive_Yield_pH_W=float(max(0,cert.trace['pH'][y].max())),
            positive_Yield_work_J=float(np.maximum(cert.trace['pH'][y],0).sum()*.00025),
            joint_stop_speed_max_rad_s=cert.terminal.metadata['handoff_joint_speed_max_rad_s'],
            strict_Yield_entry_s=cert.terminal.metadata['yield_entry_time_s'],ledger_closure_max_J=float(abs(cert.trace['ledger_error']).max()))
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source');p.add_argument('--short-family-from');p.add_argument('--out',required=True);a=p.parse_args(argv)
    if a.short_family_from:
        r=short_family(a.short_family_from,a.out)
        print(json.dumps({k:r.get(k) for k in ('feasible','selected_duration_s','first_failure','minimum_banks_J','maximum_force_N','maximum_tool_speed_m_s','max_positive_Yield_pH_W','joint_stop_speed_max_rad_s','actual_source_unchanged','seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
        return
    if not a.source:p.error('--source or --short-family-from required')
    r=diagnose(a.source,a.out)
    print(json.dumps({k:r[k] for k in ('actual_source_time_s','native_q_v_bitwise_match','requested_torque_max_error_Nm',
        'planned_native_prefix_valid','reproduced_joint_failure','exact_failure_matches','actual_source_unchanged','seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
