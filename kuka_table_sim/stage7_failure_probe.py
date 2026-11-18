"""Causal reconstruction of Stage7's first rejected private QP and raw guards.

Recorded actual history reconstructs the source state/controller bitwise. The
original rejected proposal is diagnosed on an isolated branch, explicitly
checking known already-queued reserve payloads BEFORE each prospective QP.
Continuing that shadow past a guard only reconstructs the old rejected planner;
it is not legal physical dispatch or a full successor certificate.
"""
import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from time import perf_counter
from types import FunctionType

import numpy as np


def history_computes_nominal(row):
    if row['mode'] not in ('Track','Recover','Brake','Yield','TerminalYield'):
        raise ValueError('unknown recorded supervisor mode')
    return row['mode'] in ('Track','Recover') and not row.get('pending_command',False)


def probe_first_failure(source,out):
    # Imports are lazy: the analytical Stage5 diagnostic module has no native
    # dependency or callbacks. This separate driver is explicitly opt-in.
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .oracle_physics import HumanPort,integration_state
    from .dual_fast_step import FastReplay,FastSnapshot,snapshot_signature
    from .compliant_yield import apply_torque_limits
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .recover_reference import RecoverCircularForceController,RecoveryConfig
    from .continuous_demo import DemoConfig,physical_nominal,private_clone,advance_private,Predictor,state
    from .demo_runtime import RuntimeContactLedger
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .dual_ledger import LedgerConfig
    from .demo_hands import CompositeHand
    from . import demo_qp
    from .stage5_feasibility import HardProblem,save_problem,diagnose_hard_rows,load_problem
    source=Path(source);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    read=lambda name:json.loads((source/name).read_text())
    config=DemoConfig(**read('config.json')['config']);rows=read('ticks.json');events=read('events.json')
    attempt=next(a for a in read('attempts.json') if a.get('reason')=='proposal_rejected_stored_fallback')
    target=attempt['time_s'];expected=attempt['detail']['qp'];future=attempt['detail']['time_s']
    program=CompositeHand.from_dict(read('entry_Yield.json')['actual_program'])
    with np.load(source/'physical_log.npz') as z:
        log={k:z[k].copy() for k in ('t','q','qvel','tau_a','ctrl','human_force','E_c_start','B_H_start')}
    entry=HybridSnapshot.load(source/'initial.npz');sim=entry.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:]=entry.previous;sim.power_observer=None
    port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
    recover_at=next((e['time'] for e in events if e['kind']=='verified_recover_started'),None)
    target_index=int(np.argmin(abs(log['t']-target)));cursor=0;max_request=0.;recovered=False
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal max_request,recovered
            k=cursor;row=rows[k//4];now=float(data.time)
            previous=entry.previous if k==0 else log['tau_a'][k-1]
            snapshot=FastSnapshot(integration_state(sim.model,data),float(log['E_c_start'][k]),
                float(log['B_H_start'][k]),1.,1.+config.b_E0_J,config.H_cap_J,previous.copy())
            if recover_at is not None and not recovered and abs(now-recover_at)<1e-8:
                d,*_=common._evaluate(snapshot)
                self.original=RecoverCircularForceController.from_controller(self.original,d,
                    config=RecoveryConfig(connector_duration_s=1.2,force_ramp_s=1.2));recovered=True
            if history_computes_nominal(row):
                held=sim.controller;sim.controller=self.original
                try:request,controller=physical_nominal(sim,snapshot,common)
                finally:sim.controller=held
                self.original=controller
                if row.get('requested_Nm') is None:raise RuntimeError('missing actual causal request record')
                error=float(abs(request-np.asarray(row['requested_Nm'])).max());max_request=max(max_request,error)
                if error>1e-10:raise RuntimeError(f'causal nominal request mismatch at {now}: {error}')
                self.original.filter_intervened=bool(np.max(abs(log['tau_a'][k]-request))>1e-10)
            self.tau_cmd=log['ctrl'][k].copy();return self.tau_cmd.copy()
        def observe(self,model,data,t):
            observe=getattr(self.original,'observe',None)
            if observe is not None:observe(model,data,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held
    sim.disturbance=lambda t,d:port.apply(d,log['human_force'][cursor],np.zeros(sim.model.nv))
    started=perf_counter();failure=None
    try:
        for cursor in range(target_index):
            if not np.array_equal(sim.data.qpos,log['q'][cursor]) or not np.array_equal(sim.data.qvel,log['qvel'][cursor]):
                raise RuntimeError(f'native q/v bitwise mismatch at {sim.data.time}')
            sim.advance(1)
        if not np.array_equal(sim.data.qpos,log['q'][target_index]) or not np.array_equal(sim.data.qvel,log['qvel'][target_index]):
            raise RuntimeError('source boundary q/v bitwise mismatch')
    except Exception as exc:failure=str(exc)
    sim.controller=held.original
    record=dict(actual_source_time_s=target,prospective_failure_time_s=future,native_steps=target_index,
        q_v_bitwise_match=failure is None,requested_torque_max_error_Nm=max_request,
        requested_torque_existing_tolerance_Nm=1e-10,controller_recovery_reconstructed=recovered,
        reconstruction_seconds=perf_counter()-started,first_failure=failure,
        driver_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        history='recorded actual commands/past known forces; no past QP or backup solve',
        prospective='current sampled state/candidate input/known force program; no realized future force oracle')
    if failure:
        (out/'reconstruction.json').write_text(json.dumps(record,indent=2)+'\n');return record
    snapshot=FastSnapshot(integration_state(sim.model,sim.data),float(log['E_c_start'][target_index]),
        float(log['B_H_start'][target_index]),1.,1.+config.b_E0_J,config.H_cap_J,log['tau_a'][target_index-1].copy())
    HybridSnapshot.capture(sim,snapshot.E_c,snapshot.previous,np.zeros(sim.model.nv)).save(
        out/'late_anchor.npz',B_H=snapshot.B_H,E_min=snapshot.E_min,E_cap=snapshot.E_cap,H_cap=snapshot.H_cap)
    (out/'forensic_known_program.json').write_text(json.dumps(program.to_dict(),indent=2)+'\n')
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J,
                               eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    observer=RuntimeContactLedger(sim,LedgerConfig(snapshot.E_c,1.,snapshot.B_H,snapshot.E_cap,snapshot.H_cap),paid,program,carry_previous_known=True)
    sim.power_observer=observer;sim.disturbance=observer.human.apply
    branch=private_clone(sim,program);common=CommonBrakeRollout(branch,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
    limits=replace(common.config.limits,force_low_N=config.Track_force_low_N)
    truth=FastReplay(branch,hand=program,sim_truth=True,limits=limits)
    class CapturePredictor(Predictor):
        def linearize(self,*args,**kw):
            self.last_linear=super().linearize(*args,**kw);return self.last_linear
    predictor=CapturePredictor(branch,hand=program,normal_time_scale=1.05,limits=limits,config=config)
    count=round((future-target)/.001)+1
    source_row=rows[target_index//4]
    raw=np.asarray(source_row['raw_theta_J'],float).copy();shaped=np.asarray(source_row['theta_qp_J'],float).copy()
    queued=[]
    for event in events:
        if event['kind']!='reserve_scheduled' or event['time']>target+1e-9 or event['available_at']<=target+1e-9:continue
        receipt=next((e for e in events if e['kind']=='reserve_received' and e['order']==event['order']),None)
        if receipt is None:raise RuntimeError('missing archived payload for already queued reserve order '+str(event['order']))
        queued.append(dict(order=event['order'],sampled_at=event['sampled_at'],sent_at=event['sent_at'],available_at=event['available_at'],theta_raw_J=receipt['theta_sw_J'],payload_provenance='immutable already-queued message payload recovered from later receipt by matching send order, not a future plant rollout'))
    from .dual_candidate_qp import advance_shaping
    theta=[];raw_schedule=[]
    order=source_row['reserve_order']
    for j in range(count):
        now=target+.001*j
        for packet in sorted(queued,key=lambda x:(x['available_at'],x['order'])):
            if packet['available_at']<=now+1e-9 and packet['order']>order:raw=np.asarray(packet['theta_raw_J'],float);order=packet['order']
        if j:shaped=advance_shaping(shaped,raw,np.asarray([config.gamma_E_J_s,config.gamma_H_J_s]),.001)
        theta.append(shaped.copy());raw_schedule.append(raw.copy())
    captured=[]
    def solve_capture(*args,**kwargs):
        current=state(branch);linear=predictor.last_linear
        problem=HardProblem(args[0],args[1],args[2],args[3],args[4],args[5],args[6],
            tuple(linear['hard_names']),kwargs.get('hard_tolerances'))
        folder=out/f'problem_{len(captured):02d}'
        save_problem(folder,problem,qp_data=dict(soft_A=args[7],soft_upper=args[8],normalizers=args[9],
            slack_weights=args[10],H=args[11],soft_tolerances=kwargs.get('soft_tolerances'),soft_enabled=(np.ones(len(args[8]),dtype=bool) if kwargs.get('soft_enabled') is None else kwargs['soft_enabled'])),
            metadata=dict(source_run=str(source),causal_reconstruction=True,actual_source_time_s=target,
                prospective_time_s=float(branch.data.time),snapshot_sha256=snapshot_signature(current)),
            solver_options=dict(lex_tolerance=1e-8,solver_tolerance=1e-9))
        result,attempts=demo_qp.solve_with_retry(*args,**kwargs);diagnostic=diagnose_hard_rows(problem)
        (folder/'diagnostic.json').write_text(json.dumps(diagnostic,indent=2)+'\n')
        captured.append(dict(folder=str(folder),time_s=float(branch.data.time),status=result.status,
            hard_feasible=diagnostic['original_hard_problem']['feasible'],timings=result.timings,
            tracking_cost=result.diagnostics.get('tracking_cost'),level1_optimum=result.level1_optimum,
            normalized_slack_cost=result.normalized_slack_cost,
            attempts=[dict(status=a['status'],max_iter=a['max_iter'],iterations=a['diagnostics'].get('level2_iterations'),timings=a['timings'],diagnostics=a['diagnostics']) for a in attempts]))
        return result,attempts
    globals_=dict(demo_qp.candidate.__globals__);globals_['solve_with_retry']=solve_capture
    probe=FunctionType(demo_qp.candidate.__code__,globals_,'stage5_capture_candidate',demo_qp.candidate.__defaults__)
    probe.__kwdefaults__=dict(demo_qp.candidate.__kwdefaults__)
    prospective=[]
    for j in range(count):
        current=state(branch);now=float(branch.data.time);balances=current.balances
        raw=raw_schedule[j];guard='controller' if balances[0]<=raw[0] else 'human' if balances[1]<=raw[1] else None
        request,controller=physical_nominal(branch,current,common)
        nominal=apply_torque_limits(request,current.previous,branch.arm.torque_limit,np.asarray(limits.slew_Nm_s),.001)
        checked,row,reason=probe(branch,current,nominal,program,theta[j],predictor,truth)
        prospective.append(dict(index=j,t_s=now,both_actual_private_balances_J=balances,known_raw_threshold_J=raw,shaped_threshold_J=theta[j],raw_guard_before_QP=guard,QP=row,reason=reason,original_truth_accepted=bool(checked is not None and checked.accepted)))
        if reason:
            np.savez_compressed(out/'failed_private_state.npz',state=current.state,previous=current.previous,b_E=current.balances[0],B_H=current.B_H)
            record['first_failure']=dict(index=j,unapplied_prospective_time_s=now,reason=reason,raw_guard_before_QP=guard)
            record['failed_intercept_max_error']=float(abs(np.asarray(row['soft_intercepts'])-expected['soft_intercepts']).max())
            break
        controller.filter_intervened=bool(np.max(abs(np.asarray(row['torque_Nm'])-request))>1e-10)
        advance_private(branch,row['torque_Nm'],checked,controller)
    guards=[r for r in prospective if r['raw_guard_before_QP'] is not None]
    record.update(queued_reserve_payloads=queued,prospective_records=prospective,captured_problems=captured,
        first_known_raw_guard=None if not guards else {k:guards[0][k] for k in ('t_s','both_actual_private_balances_J','known_raw_threshold_J','raw_guard_before_QP')},
        hypothesis_known_guard_preempts_failed_QP=bool(guards and record.get('first_failure') and guards[0]['t_s']<=record['first_failure']['unapplied_prospective_time_s']+1e-9),
        scope='Causal actual history then replay of rejected PRIVATE proposal only. A known future raw guard is recorded before each QP. Continuing that private rejected proposal after such a guard is diagnostic reconstruction of the original planner, not legal physical dispatch.',total_seconds=perf_counter()-started)
    (out/'summary.json').write_text(json.dumps(record,indent=2,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n');return record


def probe_guard_fixed(anchor,out):
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .continuous_demo import DemoConfig,plan_prefix,ContinuationCache,state
    from .demo_hands import CompositeHand
    from .demo_runtime import RuntimeContactLedger
    from .dual_ledger import LedgerConfig
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    anchor=Path(anchor);out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    prior=json.loads((anchor/'summary.json').read_text());cfg=DemoConfig();snapshot=HybridSnapshot.load(anchor/'late_anchor.npz');sim=snapshot.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=snapshot.previous
    with np.load(anchor/'late_anchor.npz') as z:BH=float(z['B_H']);Emin=float(z['E_min']);Ecap=float(z['E_cap']);Hcap=float(z['H_cap'])
    program=CompositeHand.from_dict(json.loads((anchor/'forensic_known_program.json').read_text()))
    base=CompositeHand(tuple(e for e in program.episodes if e.start<=float(sim.data.time)+1e-9))
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=cfg.transfer_rate_J_s,target_B_H_J=cfg.B_target_J,eta_E_J=cfg.eta_E_J,eta_H_J=cfg.eta_H_J))
    obs=RuntimeContactLedger(sim,LedgerConfig(float(snapshot.energy),Emin,BH,Ecap,Hcap),paid,base,carry_previous_known=True);sim.power_observer=obs;sim.disturbance=obs.human.apply
    before=state(sim);records=prior['prospective_records'];theta=[np.asarray(r['shaped_threshold_J']) for r in records];raw=[np.asarray(r['known_raw_threshold_J']) for r in records]
    planned,error=plan_prefix(sim,base,len(theta),theta,cfg,raw_thresholds=raw)
    if error:raise RuntimeError('fixed planner returned failure:'+str(error))
    stop=planned['stop_before_raw_guard'];commands=planned['commands']
    assert len(commands)==3 and stop['guard']=='human' and abs(stop['time_s']-25.813)<1e-8
    assert all(r['t_s']<stop['time_s']-1e-9 for r in planned['rows'])
    assert np.array_equal(state(sim).state,before.state) and np.array_equal(state(sim).balances,before.balances)
    old=np.asarray([r['QP']['torque_Nm'] for r in records[:3]]);assert np.array_equal(commands,old)
    built,failure=ContinuationCache().build(sim,base,commands,cfg)
    report=dict(scope='isolated original causal anchor, NOT inserted into any full run; fixed guard-before-QP private prefix and joint tail admission',source_anchor=str(anchor.resolve()),source_time_s=float(sim.data.time),commands=len(commands),stop_before_raw_guard=stop,no_QP_at_guard_node=True,accepted_first_three_torques_bit_identical=True,actual_source_unchanged=True,base_episode_count=len(base.episodes),excluded_future_conditional_episode_count=len(program.episodes)-len(base.episodes),joint_continuation_feasible=failure is None,joint_first_failure=failure,total_seconds=perf_counter()-started,driver_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    if built is not None:
        cert=built['cert'];report.update(paired_reserves_J=cert.remaining_reserves(0),minimum_balances_J=cert.trace['balances'].min(axis=0),max_positive_fixed_Yield_pH_W=float(max(0.,cert.trace['pH'][np.repeat(np.asarray(cert.phases)=='Yield',4)].max())),native_rows=len(cert.trace['t']),strict_Yield_entry_s=float(cert.snapshots[cert.phases.index('Yield')].state[0]))
        np.savez_compressed(out/'joint_continuation_trace.npz',**cert.trace)
    np.savez_compressed(out/'accepted_commands.npz',tau=commands)
    (out/'summary.json').write_text(json.dumps(report,indent=2,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n');return report


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',default='results/stage7_conformance_20261118/continuous_default');p.add_argument('--out',required=True);p.add_argument('--guard-fixed-from');args=p.parse_args(argv);r=probe_guard_fixed(args.guard_fixed_from,args.out) if args.guard_fixed_from else probe_first_failure(args.source,args.out)
    print(json.dumps({k:r.get(k) for k in ('actual_source_time_s','prospective_failure_time_s','q_v_bitwise_match','requested_torque_max_error_Nm','first_failure','first_known_raw_guard','hypothesis_known_guard_preempts_failed_QP','commands','stop_before_raw_guard','joint_continuation_feasible','joint_first_failure','total_seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
