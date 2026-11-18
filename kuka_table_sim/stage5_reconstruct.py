"""Causal saved-history reconstitution, then an uncommitted candidate probe.

No controller/QP/backup decisions are rerun during recorded history: recorded
actual motor commands and past known forces drive an isolated native state.
Causal nominal-controller/FT memory is rebuilt, checked against saved requests,
and used only for the short prospective failing proposal. Accepted files remain
unchanged. A mismatch stops the reconstruction instead of inventing a problem.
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


def reconstruct(source,out):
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
    from .stage5_feasibility import HardProblem,save_problem,diagnose_hard_rows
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
            hard_feasible=diagnostic['original_hard_problem']['feasible'],
            attempts=[dict(status=a['status'],max_iter=a['max_iter'],iterations=a['diagnostics'].get('level2_iterations')) for a in attempts]))
        return result,attempts
    globals_=dict(demo_qp.candidate.__globals__);globals_['solve_with_retry']=solve_capture
    probe=FunctionType(demo_qp.candidate.__code__,globals_,'stage5_capture_candidate',demo_qp.candidate.__defaults__)
    probe.__kwdefaults__=dict(demo_qp.candidate.__kwdefaults__)
    record['reproduced_failure_time_s']=None
    for j in range(count):
        current=state(branch);request,controller=physical_nominal(branch,current,common)
        nominal=apply_torque_limits(request,current.previous,branch.arm.torque_limit,np.asarray(limits.slew_Nm_s),.001)
        checked,row,reason=probe(branch,current,nominal,program,theta[j],predictor,truth)
        if reason:
            record.update(reproduced_failure_time_s=float(branch.data.time),reproduced_reason=reason,
                expected_soft_intercept_error=float(abs(np.asarray(row['soft_intercepts'])-expected['soft_intercepts']).max()),
                expected_theta_error_J=float(abs(theta[j]-expected['theta_qp_J']).max()));break
        controller.filter_intervened=bool(np.max(abs(np.asarray(row['torque_Nm'])-request))>1e-10)
        advance_private(branch,row['torque_Nm'],checked,controller)
    if record['reproduced_failure_time_s'] is None:record['first_failure']='original failure not reproduced within known-theta window'
    record.update(captured_problems=captured,total_seconds=perf_counter()-started,
        original_prospective_matrices_not_saved=True,
        provenance_limit='past physical states bitwise; requests within original runtime tolerance; failed theta/intercepts checked; no bitwise comparison to unsaved original future A/H')
    (out/'reconstruction.json').write_text(json.dumps(record,indent=2)+'\n');return record


def main(argv=None):
    p=argparse.ArgumentParser();p.add_argument('--source',default='results/stage4b-continuous-attempt6-20261118');p.add_argument('--out',required=True)
    args=p.parse_args(argv);print(json.dumps(reconstruct(args.source,args.out)))


if __name__=='__main__':main()
