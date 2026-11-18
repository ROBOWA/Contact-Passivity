"""Finite offline Stage-3 supervisor fixtures; no recovery or realtime claim.

python -m kuka_table_sim.stage3_supervised_study --out results/stage3-NEW
Each independent case starts at the saved physical on-circle sample with an
explicit initial budget. No account is reset after the first physical step.
"""
import argparse
from dataclasses import asdict, dataclass, replace
import hashlib
import json
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np

from .circular_reference import make_circle_sim
from .common_brake import AugmentedBrakeState, BrakeConfig, CommonBrakeRollout
from .compliant_yield import replay_fixed_yield
from .dual_candidate_qp import solve_candidate, tracking_hessian
from .dual_candidate_study import write
from .dual_fast_step import (FastReplay, FastSnapshot, FastLimits,
    execute_verified_candidate, snapshot_signature)
from .dual_ledger import DualLedgerObserver, LedgerConfig, KnownHumanForce
from .dual_supervisor import (DualSupervisor, SupervisorConfig, ReserveMessage,
    SettledBalances, ContinuationRef, ContinuationVerification,
    YieldEntryVerification, Mode)
from .energy_state import HybridSnapshot, controller_bytes, controller_from_bytes
from .oracle_physics import HumanPort, restore_state
from .spring_hand import QuinticAnchor, SmoothHandAnchor


@dataclass
class Tail:
    plan: object
    cursor: int = 0
    hand_signature: str | None = None

    def reserve(self):
        # One joint trajectory; include prefix zero. The debit origin MOVES.
        start=self.plan.snapshots[self.cursor].balances
        future=self.plan.trace['balances'][4*self.cursor:]
        return np.maximum(0.,np.max(start-future,axis=0)) if len(future) else np.zeros(2)


def hand_signature(hand):
    """Fingerprint the supported deterministic policy, not just object identity."""
    values=[hand.K0,hand.D0,hand.local,hand.start,hand.ramp,hand.hold,
        hand.anchor_fn.initial,hand.anchor_fn.final,hand.anchor_fn.start,hand.anchor_fn.duration]
    digest=hashlib.sha256(hand.body.encode())
    for value in values:digest.update(np.asarray(value,dtype=float).tobytes())
    return digest.hexdigest()


def prepare_entry():
    sim=make_circle_sim(record=False)
    observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1))
    sim.power_observer=observer
    sim.advance(sim.steps_for(12.))
    return sim,HybridSnapshot.capture(sim,observer.ledger.state.E_c,
        sim.data.qfrc_actuator.copy(),np.zeros(sim.model.nv)),observer


def nominal_command(sim,snapshot):
    data=mujoco.MjData(sim.model);restore_state(sim.model,data,snapshot.state)
    mujoco.mj_step1(sim.model,data)
    controller=controller_from_bytes(controller_bytes(sim.controller),sim.model)
    return controller.compute(data),controller


def make_hand(sim,strength=1.):
    data=mujoco.MjData(sim.model)
    restore_state(sim.model,data,FastSnapshot.capture(sim,sim.power_observer.ledger).state)
    mujoco.mj_step1(sim.model,data)
    p,v,*_=HumanPort(sim.model).sample(data,np.zeros(3))
    direction=v/np.linalg.norm(v);t=float(data.time)
    anchor=QuinticAnchor(p-.005*direction,p-.015*direction,t+.4,.4)
    hand=SmoothHandAnchor(anchor,40.*strength,5.*strength,start=t-1.,ramp=.2,hold=2.4)
    return hand,dict(point_m=p,velocity_m_s=v,direction=direction,
        first_anchor_m=p-.005*direction,final_anchor_m=p-.015*direction,
        anchor_motion_s=[t+.4,t+.8],release_s=[t+1.6,t+1.8],
        K_N_m=40.*strength,D_Ns_m=5.*strength,body='link5',local_m=[0.,.04,.12])


def candidate(sim,snapshot,nominal,hand,theta,predictor,truth,*,fault=None):
    """Cheap zero-slack optimum or the existing two-level candidate QP."""
    started=perf_counter()
    center=predictor.replay(snapshot,nominal)
    soft_A,soft_upper,info=predictor.local_power_rows(snapshot,nominal,theta)
    within_slew=np.all(abs(nominal-snapshot.previous)<=
        np.asarray(predictor.limits.slew_Nm_s)*sim.timing.control_period+1e-7)
    cheap=center.accepted and within_slew and np.all(soft_upper>=-1e-8)
    row=dict(cheap_nominal=bool(cheap),theta_qp_J=theta,soft_intercepts=soft_upper,
        soft_model=info,active_rows=[],slack=[0.,0.],linearization_s=0.,solve_s=0.)
    if fault=='qp_hard_infeasible':
        sol=solve_candidate(nominal,snapshot.previous,sim.arm.torque_limit,
            np.asarray(predictor.limits.slew_Nm_s),sim.timing.control_period,
            np.zeros((1,7)),np.array([-1.]),soft_A,soft_upper,
            np.ones(2),np.ones(2),np.eye(7),soft_enabled=info.get('soft_enabled'))
        row.update(status=sol.status,injection='impossible zero hard row <= -1; ample actual balances',
            injected_hard_row_margin=-1.,
            elapsed_s=perf_counter()-started)
        return None,row,'qp_hard_infeasible'
    if cheap:
        torque=nominal.copy();row['status']='solved_nominal'
    else:
        linear=predictor.linearize(snapshot,nominal)
        H=tracking_hessian(np.diag(1./sim.arm.torque_limit**2),linear['Jlin'],
            linear['Jang'],linear['L'],10.*np.eye(3),.1)
        sol=solve_candidate(nominal,snapshot.previous,sim.arm.torque_limit,
            np.asarray(predictor.limits.slew_Nm_s),sim.timing.control_period,
            linear['hard_A'],linear['hard_upper'],soft_A,soft_upper,
            np.ones(2),np.ones(2),H,hard_tolerances=linear['hard_tolerances'],
            soft_tolerances=np.array([1e-8,1e-8]),soft_enabled=info.get('soft_enabled'))
        row.update(status=sol.status,slack=sol.sigma,linearization_s=linear['seconds'],
            solver_timings_s=sol.timings,diagnostics=sol.diagnostics)
        if not sol.solved:
            row['elapsed_s']=perf_counter()-started
            return None,row,'qp_hard_infeasible' if sol.status=='hard_affine_infeasible' else 'qp_solver_failure'
        torque=sol.torque
        residual=linear['hard_A']@sol.delta-linear['hard_upper']
        row['active_rows']=[name for name,r in zip(linear['hard_names'],residual) if r>=-1e-7]
    row.update(delta_peak_Nm=float(abs(torque-nominal).max()),torque_Nm=torque,
        slew_peak_Nm_s=float((abs(torque-snapshot.previous)/sim.timing.control_period).max()))
    delta=torque-nominal
    soft_margin=soft_upper+np.asarray(row['slack'])-soft_A@delta
    row.update(nominal_Nm=nominal,delta_Nm=delta,soft_row_margins=soft_margin,
        active_soft_rows=[label for label,margin in zip(
            ['human_HOCBF','controller_rate'],soft_margin) if info.get('soft_enabled',[True,True])[0 if label=='human_HOCBF' else 1] and margin<=1e-7],
        affine_soft_A=soft_A)
    if fault=='qp_timeout':
        row.update(injection='explicit virtual deadline miss; no measured-wall 1ms cutoff',
            elapsed_s=perf_counter()-started)
        return None,row,'qp_timeout'
    verified=truth.replay(snapshot,torque)
    predicted=predictor.replay(snapshot,torque)
    row.update(truth_accepted=verified.accepted,truth_reasons=verified.reasons,
        verification_s=verified.seconds,
        model_prefix_debit_error_J=float(abs(predicted.trace['debit']-verified.trace['debit']).max()))
    residual,names,tolerance,raw=truth.hard_values(snapshot,verified.trace)
    limiting=int(np.argmax(residual))
    row['verifier_limiting_row']=dict(name=names[limiting],raw_residual=float(raw[limiting]),
        tolerance=float(tolerance[limiting]),margin=float(-residual[limiting]))
    if fault=='qp_solved_rejected':
        strict=FastReplay(sim,hand=hand,sim_truth=True,
            limits=replace(truth.limits,force_high_N=9.))
        injected=strict.replay(snapshot,torque)
        row.update(injection='test-only verifier force ceiling 9N instead of 15N',
            injected_rejected=not injected.accepted,injected_reasons=injected.reasons)
        residual,names,tolerance,raw=strict.hard_values(snapshot,injected.trace)
        limiting=int(np.argmax(residual))
        row['injected_rejection_row']=dict(name=names[limiting],raw_residual=float(raw[limiting]),
            tolerance=float(tolerance[limiting]))
        if injected.accepted:raise RuntimeError('rejection injection did not reject')
        return None,row,'qp_solved_rejected'
    row['elapsed_s']=perf_counter()-started
    if not verified.accepted:return None,row,'qp_solved_rejected'
    return verified,row,None


def run_case(source,entry,out,*,name,strength=1.,E_c0=20.,B_H0=.05,
             track_ticks=6,fault=None,yield_duration=2.5,eta_E_J=.001):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    sim=entry.fork(source)
    # INTEGRATION restores ctrl but not derived qfrc_actuator. Carry the sampled
    # ACTUAL previous motor output explicitly for the first slew/held step.
    sim.data.qfrc_actuator[:]=entry.previous
    config=LedgerConfig(E_c0,1.,B_H0,None,.1)
    observer=DualLedgerObserver(sim,config);sim.power_observer=observer
    hand,hand_info=make_hand(sim,strength)
    channel=KnownHumanForce(sim,hand,body=hand.body,local=hand.local)
    observer.human=channel;sim.disturbance=channel.apply
    brake_config=BrakeConfig(yield_duration_s=yield_duration)
    common=CommonBrakeRollout(sim,hand=hand,config=brake_config)
    predictor=FastReplay(sim,hand=hand,normal_time_scale=1.05)
    truth=FastReplay(sim,hand=hand,sim_truth=True)
    dispatch_truth=FastReplay(sim,hand=hand,sim_truth=True,limits=brake_config.limits)
    supervisor=DualSupervisor(SupervisorConfig(eta_E_J=eta_E_J,eta_H_J=.00005,
        yield_power_tolerance_W=1e-7),theta_qp_J=(.1,.00015),event_prefix=name)
    initial=FastSnapshot.capture(sim,observer.ledger)
    np.savez_compressed(out/'initial.npz',state=initial.state,previous=initial.previous,
        E_c=initial.E_c,B_H=initial.B_H,controller=np.frombuffer(controller_bytes(sim.controller),np.uint8))
    initial_plan=common.plan(AugmentedBrakeState.capture(sim,observer.ledger))
    write(out/'initial_continuation.json',dict(feasible=initial_plan.feasible,
        first_failure=initial_plan.first_failure,reserves_J=initial_plan.reserves_J,
        seconds=initial_plan.seconds,metadata=initial_plan.metadata))
    summary=dict(name=name,initial_ledger=asdict(config),hand=hand_info,
        brake_config=asdict(brake_config),supervisor_config=asdict(supervisor.config),
        initial_reserves_J=initial_plan.reserves_J,initial_plan_feasible=initial_plan.feasible,
        first_failure=initial_plan.first_failure,initial_time_s=float(sim.data.time),
        predictor_scale=1.05,independent_original_model_verifier=True,
        empirical_margins_only=True,no_floor_clipping=True,in_run_resets=0)
    if not initial_plan.feasible:
        summary.update(completed=False,expected_out_of_domain=B_H0==0.,applied_steps=0,
            wall_seconds=perf_counter()-started)
        write(out/'summary.json',summary);return summary
    current_ref=ContinuationRef(name+'-initial',snapshot_signature(initial),float(sim.data.time),
        Tail(initial_plan,hand_signature=hand_signature(hand)))
    checked_snapshot=initial
    proof_counts=dict(exact_verified_tail=0,replayed_tail=0)

    def verify(ref,now,signature):
        payload=ref.payload;plan=payload.plan;c=payload.cursor
        expected=snapshot_signature(plan.snapshots[c])
        exact=(signature==expected and snapshot_signature(checked_snapshot)==signature
            and common.replay.model_sha256==plan.metadata['model_sha256']
            and payload.hand_signature==hand_signature(hand)
            and plan.feasible and c<len(plan.commands))
        if exact:
            proof_counts['exact_verified_tail']+=1;valid=True;failure=''
        else:
            proof_counts['replayed_tail']+=1
            replayed=common.replay_tail(checked_snapshot,plan.commands[c:],plan.phases[c:])
            valid=replayed.feasible;failure=str(replayed.first_failure)
            if valid:
                # Fresh verification replaces the cached state/reserve origin.
                # An old R alone is never evidence for this changed state.
                ref.payload.plan=replayed;ref.payload.cursor=0
                ref.payload.hand_signature=hand_signature(hand)
                plan=replayed;c=0
        return ContinuationVerification(valid,signature,now,now+(len(plan.commands)-c)*.001,
            valid,valid,valid,plan.commands[c:] if valid else None,failure)

    t0=float(sim.data.time);R=current_ref.payload.reserve()
    supervisor.initialize(t0,ReserveMessage(0,t0,t0,t0,*R,current_ref.identifier),
        current_ref,snapshot_signature(initial),verify)
    supervisor.note_slow_sample(t0)
    rows=[];track_count=0;send_order=0;last_trace=None;yield_start_index=None
    counterfactual=None;halt=None
    actual_prefix_error=0.

    def audit_commit(result):
        nonlocal actual_prefix_error
        settled=np.array([[r['b_E'],r['B_H']] for r in observer.rows[-4:]])
        error=float(abs(settled-result.trace['balances']).max())
        actual_prefix_error=max(actual_prefix_error,error)
        if error>1e-10:raise RuntimeError('committed prefix differs from verifier')
    # Stop at the finite certified suffix end, never extend it indefinitely.
    for tick in range(10000):
        now=float(sim.data.time);current=FastSnapshot.capture(sim,observer.ledger)
        checked_snapshot=current;sig=snapshot_signature(current)
        if supervisor.slow_due(now):
            send_order+=1;R=current_ref.payload.reserve()
            latency=.002+.001*(send_order%2)
            supervisor.schedule_reserve(ReserveMessage(send_order,now,now,now+latency,
                *R,current_ref.identifier),now)
            supervisor.note_slow_sample(now)
        maxph=None if last_trace is None else float(last_trace['pH'].max())
        gross=0. if last_trace is None else float(np.maximum(last_trace['pH'],0).sum()*.00025)
        decision=supervisor.fast_tick(now,SettledBalances(now,*current.balances,maxph,gross),sig,verify)
        row=dict(t_s=now,mode=decision.mode,guard=decision.guard,
            actual_balances_J=current.balances,theta_sw_J=decision.theta_sw_J,
            theta_qp_J=decision.theta_qp_J,reserve_order=decision.reserve_order,
            reserve_age_s=decision.reserve_age_s,event_id=decision.event_id,
            terminal_latched=decision.terminal_latched,
            task_phase_rad=float(sim.controller.circle_phase))
        if decision.failure:halt=decision.failure;rows.append(row);break
        if decision.qp_allowed:
            nominal,controller=nominal_command(sim,current)
            injected=fault if track_count==1 else None
            result,qp,reason=candidate(sim,current,nominal,hand,
                supervisor.theta_qp,predictor,truth,fault=injected)
            row['qp']=qp
            if reason is None:
                final=result.trace['balances'][-1]
                following=FastSnapshot(result.final_state.copy(),float(final[0]+current.E_min),
                    float(final[1]),current.E_min,current.E_cap,current.H_cap,result.trace['tau_a'][-1].copy())
                plan=common.plan(AugmentedBrakeState(following,now+.001,
                    task_phase_rad=float(controller.circle_phase)))
                row['successor_plan_seconds']=plan.seconds
                row['successor_reserves_J']=plan.reserves_J
                if plan.feasible:
                    proposed=ContinuationRef(name+f'-successor-{tick}',snapshot_signature(following),now,
                        Tail(plan,hand_signature=hand_signature(hand)))
                    checked_snapshot=following
                    admitted,_=supervisor.check_successor(proposed,now,snapshot_signature(following),verify)
                    checked_snapshot=current
                else:admitted=False
                if not admitted:
                    reason='qp_solved_rejected';row['successor_failure']=plan.first_failure
            if reason is not None:
                checked_snapshot=current
                decision=supervisor.candidate_fault(reason,now,sig,verify)
                row['fault']=reason;row['mode']=decision.mode
                if decision.failure:halt=decision.failure;rows.append(row);break
            else:
                sim.controller=controller
                execute_verified_candidate(sim,current,qp['torque_Nm'],result,hand=hand)
                audit_commit(result)
                row['track_path_error_m']=float(np.linalg.norm(result.trace['tool'][-1,:2]-controller.x_d[:2]))
                row['track_force_error_N']=float(result.trace['Fn'][-1]-controller._force_desired(now))
                row['requested_torque_Nm']=qp['torque_Nm']
                actual=FastSnapshot.capture(sim,observer.ledger)
                if snapshot_signature(actual)!=snapshot_signature(following):
                    halt='actual_successor_differs_from_preverified_state';row['failure']=halt;rows.append(row);break
                checked_snapshot=actual
                if not supervisor.install_continuation(proposed,float(sim.data.time),snapshot_signature(actual),verify):
                    halt='actual_successor_continuation_install_failed';rows.append(row);break
                current_ref=proposed;last_trace=result.trace;track_count+=1
                row['dispatched_phase']='Track';rows.append(row)
                if fault is None and track_count>=track_ticks:break
                continue
        # Guard or explicit candidate failure: execute ONLY current verified suffix.
        payload=current_ref.payload;plan=payload.plan;c=payload.cursor
        phase=plan.phases[c];torque=plan.commands[c]
        if phase=='Yield' and supervisor.mode==Mode.BRAKE:
            remaining=plan.trace['pH'][4*c:]
            decision=supervisor.finish_brake(now,sig,YieldEntryVerification(sig,now,
                supervisor.config.fixed_yield_policy_id,True,True,True,True,
                float(max(0.,remaining.max())),(len(plan.commands)-c)*.001))
            if decision.failure:halt=decision.failure;rows.append(row);break
            yield_start_index=len(observer.rows)
            entry_config=LedgerConfig(current.E_c,current.E_min,current.B_H,current.E_cap,current.H_cap)
            _,counter_arrays,counter_summary=replay_fixed_yield(sim,entry_config,hand=None,
                horizon_s=(len(plan.commands)-c)*.001)
            counterfactual=(counter_arrays,counter_summary)
            np.savez_compressed(out/'yield_entry.npz',state=current.state,previous=current.previous,
                balances=current.balances)
        verified=dispatch_truth.replay(current,torque)
        if not verified.accepted:
            halt='dispatch_truth_rejected:'+','.join(verified.reasons);row['failure']=halt;rows.append(row);break
        execute_verified_candidate(sim,current,torque,verified,hand=hand)
        audit_commit(verified)
        row['requested_torque_Nm']=plan.requested_commands[c]
        last_trace=verified.trace;row['dispatched_phase']=phase;row['mode']=supervisor.mode.value
        rows.append(row);payload=Tail(plan,c+1,hand_signature(hand))
        if payload.cursor==len(plan.commands):break
        actual=FastSnapshot.capture(sim,observer.ledger);checked_snapshot=actual
        current_ref=ContinuationRef(name+f'-tail-{tick}',snapshot_signature(actual),float(sim.data.time),payload)
        if not supervisor.install_continuation(current_ref,float(sim.data.time),snapshot_signature(actual),verify):
            halt='actual_tail_install_failed';break
    arrays=observer.arrays()
    np.savez_compressed(out/'physical_log.npz',**arrays)
    write(out/'ticks.json',rows);write(out/'events.json',supervisor.events)
    phase=np.array([r['dispatched_phase'] for r in rows if 'dispatched_phase' in r])
    qp_rows=[r['qp'] for r in rows if 'qp' in r]
    applied_qp=[r['qp'] for r in rows if r.get('dispatched_phase')=='Track']
    track_rows=[r for r in rows if r.get('dispatched_phase')=='Track']
    stopped_phases=[r['task_phase_rad'] for r in rows if r.get('dispatched_phase') in ('Delay','Brake','Yield')]
    summary.update(completed=halt is None,first_failure=halt,applied_steps=len(phase),
        physical_duration_s=float(sim.data.time)-t0,track_steps=track_count,
        modes=sorted(set(r['mode'] for r in rows)),terminal_latched=supervisor.terminal_latched,
        latch_time_s=supervisor.terminal_latch_time,yield_entry_time_s=supervisor.strict_yield_entry_time,
        final_mode=supervisor.mode.value,proof_counts=proof_counts,
        E_c_final_J=observer.ledger.state.E_c,B_H_final_J=observer.ledger.state.B_H,
        minimum_balances_J=[float(min(E_c0-1.,arrays['b_E'].min())),float(min(B_H0,arrays['B_H'].min()))],
        ledger_closure_max_J=float(abs(arrays['ledger_error']).max()),
        human_force_peak_N=float(np.linalg.norm(arrays['human_force'],axis=1).max()),
        force_range_N=[float(arrays['task_force'][:,2].min()),float(arrays['task_force'][:,2].max())],
        positive_human_work_all_J=float(np.maximum(arrays['p_H'],0).sum()*.00025),
        qp_calls=len(qp_rows),qp_statuses=[r['status'] for r in qp_rows],
        proposed_intervention_fraction=float(np.mean([r.get('delta_peak_Nm',0.)>1e-4 for r in qp_rows])) if qp_rows else 0.,
        intervention_fraction=float(np.mean([r.get('delta_peak_Nm',0.)>1e-4 for r in applied_qp])) if applied_qp else 0.,
        intervention_fraction_all_applied_steps=sum(r.get('delta_peak_Nm',0.)>1e-4 for r in applied_qp)/max(1,len(phase)),
        qp_delta_peak_Nm=max([r.get('delta_peak_Nm',0.) for r in applied_qp],default=0.),
        actual_vs_verified_prefix_error_max_J=actual_prefix_error,
        track_path_RMS_m=float(np.sqrt(np.mean([r['track_path_error_m']**2 for r in track_rows]))) if track_rows else None,
        track_force_RMS_N=float(np.sqrt(np.mean([r['track_force_error_N']**2 for r in track_rows]))) if track_rows else None,
        phase_frozen_in_Brake_Yield=not stopped_phases or float(np.ptp(stopped_phases))<1e-12,
        model_prefix_debit_error_max_J=max([r.get('model_prefix_debit_error_J',0.) for r in qp_rows],default=0.),
        slew_peak_Nm_s=float((abs(np.diff(np.vstack((initial.previous,arrays['tau_a'][::4])),axis=0))/.001).max()),
        wall_seconds=perf_counter()-started)
    if yield_start_index is not None and len(arrays['t'])>yield_start_index:
        y={k:v[yield_start_index:] for k,v in arrays.items()}
        counter,coast=counterfactual
        extra=np.linalg.norm(y['human_point']-counter['human_point'][:len(y['t'])],axis=1)
        summary['yield']=dict(max_positive_p_H_W=float(max(0.,y['p_H'].max())),
            positive_human_work_J=float(np.maximum(y['p_H'],0).sum()*.00025),
            actual_deflection_m=float(np.linalg.norm(y['human_point']-y['human_point'][0],axis=1).max()),
            coast_subtracted_deflection_m=float(extra.max()),threshold_m=.001,
            nohand=coast,final_hand_force_N=y['human_force'][-1].tolist(),
            quiet_tail_duration_s=float(sim.data.time)-(t0+1.8))
        np.savez_compressed(out/'yield_nohand_counterpart.npz',**counter)
    summary['checks']=dict(no_actual_floor_crossing=min(summary['minimum_balances_J'])>=0.,
        ledger_closure=summary['ledger_closure_max_J']<=1e-10,
        prefix_agrees_with_independent_verifier=actual_prefix_error<=1e-10,
        phase_frozen=summary['phase_frozen_in_Brake_Yield'],
        actual_slew=bool(np.all(abs(np.diff(np.vstack((initial.previous,arrays['tau_a'][::4])),axis=0))/.001
            <=np.asarray(brake_config.limits.slew_Nm_s)+1e-7)),
        actual_torque=bool(np.all(abs(arrays['tau_a'])<=sim.arm.torque_limit+1e-7)),
        strict_yield_power=summary.get('yield',{}).get('max_positive_p_H_W',0.)<=1e-7,
        no_unexpected_contact=not np.any(arrays['n_unexpected']))
    summary['completed']=summary['completed'] and all(summary['checks'].values())
    if not summary['completed'] and summary['first_failure'] is None:
        summary['first_failure']='failed_checks:'+','.join(k for k,v in summary['checks'].items() if not v)
    if supervisor.terminal_latched:
        summary['terminal_rejoin_refill_denied']=[]
        for fn in (supervisor.request_resume,supervisor.request_transfer):
            try:fn()
            except PermissionError:summary['terminal_rejoin_refill_denied'].append(True)
    write(out/'summary.json',summary)
    return summary


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--case',choices=['all','weak','medium','strong','terminal','hard','timeout','reject','zero'],default='all')
    args=parser.parse_args(argv);args.out.mkdir(parents=True,exist_ok=False)
    started=perf_counter();source,entry,warmup=prepare_entry()
    cases={}
    chosen=['weak','medium','strong','terminal','hard','timeout','reject','zero'] if args.case=='all' else [args.case]
    for name in chosen:
        kw=dict(name=name)
        if name=='weak':kw.update(strength=.1)
        if name=='medium':kw.update(strength=.6,B_H0=.00035)
        if name=='strong':kw.update(B_H0=.000179921577930855+.00005+.000005,track_ticks=12)
        if name=='terminal':kw.update(E_c0=1.+.0152568661080252+.002,eta_E_J=.003)
        if name in ('hard','timeout','reject'):
            kw.update(fault={'hard':'qp_hard_infeasible','timeout':'qp_timeout','reject':'qp_solved_rejected'}[name])
        if name=='zero':kw.update(B_H0=0.)
        print('CASE',name,flush=True)
        cases[name]=run_case(source,entry,args.out/name,**kw)
        print(json.dumps(dict(name=name,completed=cases[name]['completed'],failure=cases[name]['first_failure'],
            track_steps=cases[name].get('track_steps'),mode=cases[name].get('final_mode'))),flush=True)
    write(args.out/'summary.json',dict(cases=cases,wall_seconds=perf_counter()-started,
        source='accepted Stage2 circle 12s physical snapshot; independent fixture budgets',
        stage='Stage3 finite offline fixtures, no Recover/refill/integrated multi-push'))
    return 0 if all(v['completed'] or k=='zero' and v.get('expected_out_of_domain') for k,v in cases.items()) else 2


if __name__=='__main__':raise SystemExit(main())
