"""Three-step repaired candidate-only window after exact causal reconstruction.

Recorded past commands rebuild the accepted late controller/physical state.
Only the next three current-QP candidates are then propagated on isolated
copies using original-plant fast-step verification. No supervisor clock/queue
is restored, no full-run state is reset, and this is not a full successor
continuation or closed-loop acceptance certificate.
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


def known_theta_schedule(theta,raw,gamma,start,count,next_unknown_delivery,Tf=.001):
    from .dual_candidate_qp import advance_shaping
    if count and start+(count-1)*Tf>=next_unknown_delivery-1e-9:
        raise ValueError('prospective probe would cross a missing reserve packet')
    result=[np.asarray(theta).copy()]
    for _ in range(1,count):result.append(advance_shaping(result[-1],raw,gamma,Tf))
    return result[:count]


def probe_window(source,out):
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
    import importlib.util,sys
    source=Path(source);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    read=lambda name:json.loads((source/name).read_text())
    config=DemoConfig(**read('config.json')['config']);rows=read('ticks.json');events=read('events.json')
    attempt=next(a for a in read('attempts.json') if a.get('reason')=='proposal_rejected_stored_fallback' and a['time_s']>60)
    target=attempt['time_s'];expected=attempt['detail']['qp'];future=attempt['detail']['time_s']
    program=CompositeHand.from_dict(read('entry_TerminalYield.json')['actual_program'])
    with np.load(source/'physical_log.npz') as z:
        log={k:z[k].copy() for k in ('t','q','qvel','tau_a','ctrl','human_force','E_c_start','B_H_start')}
    entry=HybridSnapshot.load(source/'initial.npz');sim=entry.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:]=entry.previous;sim.power_observer=None
    port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
    recover_at=next(e['time'] for e in events if e['kind']=='verified_recover_started')
    target_index=int(np.argmin(abs(log['t']-target)));cursor=0;max_request=0.;recovered=False
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal max_request,recovered
            k=cursor;row=rows[k//4];now=float(data.time)
            previous=entry.previous if k==0 else log['tau_a'][k-1]
            snapshot=FastSnapshot(integration_state(sim.model,data),float(log['E_c_start'][k]),
                float(log['B_H_start'][k]),1.,1.+config.b_E0_J,config.H_cap_J,previous.copy())
            if not recovered and abs(now-recover_at)<1e-8:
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
    next_delivery=min(e['available_at'] for e in events if e['kind']=='reserve_scheduled'
        and e['time']<=target+1e-9 and e['available_at']>target+1e-9)
    source_row=rows[target_index//4]
    theta=known_theta_schedule(source_row['theta_qp_J'],source_row['raw_theta_J'],
        np.asarray([config.gamma_E_J_s,config.gamma_H_J_s]),target,count,next_delivery)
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
    # Load the immutable accepted solver only for comparison of old SUCCESSFUL
    # prospective nodes 00/01. It never replaces the current live solver.
    legacy_path=Path('results/stage6_solver_20261118/gateA_saved/dual_candidate_qp.py')
    legacy_name='kuka_table_sim._stage6_legacy_reference'
    spec=importlib.util.spec_from_file_location(legacy_name,legacy_path)
    legacy=importlib.util.module_from_spec(spec);sys.modules[legacy_name]=legacy;spec.loader.exec_module(legacy)
    prospective=[]
    for j in range(count):
        current=state(branch);request,controller=physical_nominal(branch,current,common)
        nominal=apply_torque_limits(request,current.previous,branch.arm.torque_limit,np.asarray(limits.slew_Nm_s),.001)
        checked,row,reason=probe(branch,current,nominal,program,theta[j],predictor,truth)
        comparison=None
        if j<2:
            archive=Path('results/stage5_boundaries_20261118/late_level2_reconstruction')/f'problem_{j:02d}'
            p,qp,meta=load_problem(archive)
            options=dict(meta['solver_options'],hard_tolerances=p.hard_tolerances,torque_tolerance=p.torque_tolerance_Nm,max_iter=300000)
            if 'soft_tolerances' in qp:options['soft_tolerances']=qp['soft_tolerances']
            old=legacy.solve_candidate(p.nominal,p.previous,p.magnitude_limits,p.slew_limits_Nm_s,p.dt,
                p.hard_A,p.hard_upper,qp['soft_A'],qp['soft_upper'],qp['normalizers'],qp['slack_weights'],qp['H'],**options)
            delta=np.asarray(row['torque_Nm'])-nominal if reason is None else None
            comparison=dict(scope='old successful UNAPPLIED prospective node, not accepted historical physical step',
                old_status=old.status,old_solved=old.solved,delta_max_abs_difference_Nm=None if delta is None or old.delta is None else float(abs(delta-old.delta).max()),
                delta_bitwise_equal=False if delta is None or old.delta is None else bool(np.array_equal(delta,old.delta)))
        item=dict(index=j,t_s=float(branch.data.time),theta_qp_J=theta[j],reason=reason,QP=row,
            original_truth_accepted=bool(checked is not None and checked.accepted),legacy_successful_node_comparison=comparison)
        prospective.append(item)
        if reason:
            record['first_failure']=dict(index=j,time_s=float(branch.data.time),reason=reason);break
        controller.filter_intervened=bool(np.max(abs(np.asarray(row['torque_Nm'])-request))>1e-10)
        advance_private(branch,row['torque_Nm'],checked,controller)
    record.update(repaired_window_passed=len(prospective)==count and all(r['reason'] is None and r['original_truth_accepted'] for r in prospective),
        prospective_steps=len(prospective),expected_steps=count,prospective_end_time_s=float(branch.data.time),
        old_successful_prospective_nodes_preserved=all(r['legacy_successful_node_comparison']['delta_max_abs_difference_Nm']<=1e-10 for r in prospective[:2]),
        captured_problems=captured,prospective_records=prospective,total_seconds=perf_counter()-started,
        full_supervisor_or_successor_continuation_verified=False,
        original_prospective_matrices_not_saved=True,
        provenance_limit='past physical/controller history matches accepted record; 3ms candidate-only original-model prefixes; no full manager packet state or successor common tail restored; final forensic force program is not a future-plant oracle and is not an arbitrary-input certificate')
    (out/'summary.json').write_text(json.dumps(record,indent=2,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n');return record


def main(argv=None):
    p=argparse.ArgumentParser();p.add_argument('--source',default='results/stage4b-continuous-attempt6-20261118');p.add_argument('--out',required=True)
    args=p.parse_args(argv);r=probe_window(args.source,args.out);print(json.dumps({k:r.get(k) for k in ('repaired_window_passed','prospective_steps','expected_steps','prospective_end_time_s','old_successful_prospective_nodes_preserved','first_failure','total_seconds')}))


if __name__=='__main__':main()
