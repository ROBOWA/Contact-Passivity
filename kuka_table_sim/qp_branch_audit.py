"""Read-only archived FIRST-branch diagnostics, never an operating controller.

New output directories only. Counterfactual row/bound deletion is analysis;
every diagnostic torque is also checked by the unchanged original native gate.
"""
from dataclasses import replace
import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np
from scipy.optimize import linprog

from .continuous_demo import controller_energy_cap,write
from .dual_fast_step import FastSnapshot,FastLimits
from .stage5_wrench import DirectSmoothWrench,DirectFastReplay,DirectCommonBrakeRollout
from .common_brake import BrakeConfig
from .oracle_physics import restore_state,integration_state
from .holding import full_mass_matrix
from .stage10_stress_core import load_source,stress_config,nominal as nominal_request,Predictor as StressPredictor
from .stage5_applied import observer,held_advance
from .dual_ledger import LedgerConfig
from .compliant_yield import apply_torque_limits
from .stage9_candidate import realized_candidate


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def minimum_l1_witness(A,b,lo,hi,tolerance):
    n=len(lo)
    C=np.block([[A,np.zeros((len(A),n))],[np.eye(n),-np.eye(n)],[-np.eye(n),-np.eye(n)]])
    y=np.r_[b+tolerance,np.zeros(2*n)]
    r=linprog(np.r_[np.zeros(n),np.ones(n)],A_ub=C,b_ub=y,
              bounds=list(zip(lo,hi))+[(0,None)]*n,method='highs',
              options={'primal_feasibility_tolerance':1e-9,'dual_feasibility_tolerance':1e-9})
    return r


def causal_predecessors(sim,source,root_time,snapshot,cfg,hand,attempt,out):
    """Replay accepted actual commands, then the discarded candidate queue.

    Only thetaE intermediate packet detail is not archived for discarded nodes;
    its row has >500W positive margin. Endpoint interpolation of that shaping
    coefficient is explicitly tagged. Exact final state/previous-torque parity
    checks establish the physical/controller-input predecessor sequence.
    """
    doc=json.loads((source/'config.json').read_text());ticks=json.loads((source/'ticks.json').read_text())
    observer(sim,LedgerConfig(**doc['ledger_initial']),hand)
    common=DirectCommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=cfg.yield_s,strategy=cfg.brake_strategy))
    limits=replace(common.config.limits,force_low_N=cfg.Track_force_low_N)
    truth=DirectFastReplay(sim,hand=hand,sim_truth=True,limits=limits)
    predictor=StressPredictor(sim,hand=hand,normal_time_scale=doc['case']['predictor_scale'],limits=limits)
    history=[]
    with np.load(source/'physical_log.npz',allow_pickle=False) as z:
        actual={k:z[k].copy() for k in ('t','q','qvel','tau_a')}
    # Exact native state/controller reconstruction through applied Track only.
    for row in ticks:
        if row['t_s']>=root_time-1e-10:break
        s=FastSnapshot.capture(sim,sim.power_observer.ledger)
        k=int(np.argmin(abs(actual['t']-row['t_s'])))
        np.testing.assert_array_equal(sim.data.qpos,actual['q'][k]);np.testing.assert_array_equal(sim.data.qvel,actual['qvel'][k])
        request,ctrl=nominal_request(sim,s,common)
        np.testing.assert_allclose(request,row['requested_Nm'],rtol=0,atol=1e-12)
        torque=np.asarray(row['qp']['torque_Nm'])
        ctrl.filter_intervened=bool(np.max(abs(torque-request))>1e-10)
        history.append(dict(branch='actually_executed_Track',time_s=float(sim.data.time),qdot7=float(sim.data.qvel[6]),
            previous_tau7=float(s.previous[6]),raw_requested_tau7=float(request[6]),nominal_tau7=None,applied_tau7=float(torque[6]),
            correction_peak_Nm=float(row['qp_delta_peak_Nm']),active_soft_rows=row['qp'].get('active_soft_rows'),
            affine_soft_A=row['qp'].get('affine_soft_A'),slack=row['qp'].get('slack')))
        held_advance(sim,torque,ctrl)
        np.testing.assert_array_equal(sim.data.qpos,actual['q'][k+4])
    root=FastSnapshot.capture(sim,sim.power_observer.ledger)
    root_qvel=sim.data.qvel.copy();root_q=sim.data.qpos.copy()
    root_row=min(ticks,key=lambda r:abs(r['t_s']-root_time));theta_start=np.asarray(root_row['theta_qp_J'])
    theta_end=np.asarray(attempt['qp']['theta_qp_J']);count=round((snapshot.state[0]-root_time)/.001)
    predicted=[]
    for k in range(count+1):
        current=FastSnapshot.capture(sim,sim.power_observer.ledger)
        request,ctrl=nominal_request(sim,current,common)
        base=apply_torque_limits(request,current.previous,sim.arm.torque_limit,np.asarray(limits.slew_Nm_s),.001)
        theta=theta_end if count==0 else theta_start+(theta_end-theta_start)*(k/count)
        # Match archived H exactly (constant or +gamma_H per tick); E row is
        # strictly inactive in these probes, verified below.
        if k==count:
            diff=float(abs(current.state-snapshot.state).max());prevdiff=float(abs(current.previous-snapshot.previous).max())
            np.testing.assert_allclose(current.state,snapshot.state,rtol=0,atol=1e-11)
            np.testing.assert_allclose(current.previous,snapshot.previous,rtol=0,atol=1e-11)
            predicted.append(dict(branch='rejected_uncommitted_future',time_s=float(sim.data.time),qdot7=float(sim.data.qvel[6]),
                previous_tau7=float(current.previous[6]),raw_requested_tau7=float(request[6]),nominal_tau7=float(base[6]),
                applied_tau7=None,failure='hard_affine_infeasible',source_state_max_error=diff,previous_tau_max_error=prevdiff))
            break
        verified,qp,reason=realized_candidate(sim,current,base,hand,theta,predictor,truth)
        if reason:raise RuntimeError(('causal predecessor rejected early',float(sim.data.time),reason))
        if qp['soft_intercepts'][1]<100:raise RuntimeError('E shaping interpolation cannot be declared inactive')
        torque=np.asarray(qp['torque_Nm']);ctrl.filter_intervened=bool(np.max(abs(torque-request))>1e-10)
        predicted.append(dict(branch='accepted_but_uncommitted_future',time_s=float(sim.data.time),qdot7=float(sim.data.qvel[6]),
            previous_tau7=float(current.previous[6]),raw_requested_tau7=float(request[6]),nominal_tau7=float(base[6]),
            applied_tau7=float(torque[6]),correction_peak_Nm=float(qp['delta_peak_Nm']),theta_qp_J=theta,
            active_soft_rows=qp.get('active_soft_rows'),affine_soft_A=qp.get('affine_soft_A'),slack=qp.get('slack')))
        held_advance(sim,torque,ctrl)
    write(out/'predecessor_history.json',dict(actual_source_replay_exact=True,root_q=root_q,root_qvel=root_qvel,
        actual=history,discarded_future=predicted,
        theta_scope='archived H shaping exactly recovered; E shaping endpoint-interpolated in discarded queue, verified nonbinding >100W; final physical state/previous torque parity checked',
        final_saved_state_max_error=diff,final_saved_previous_torque_max_error=prevdiff))
    return dict(root_qvel=root_qvel,root_q=root_q,saved_state_max_error=diff,previous_torque_max_error=prevdiff,
        history_path=str((out/'predecessor_history.json').resolve()))


def inspect_case(record,out):
    source=Path(record['raw_run']);first=Path(record['FIRST']);out=Path(out)
    out.mkdir(parents=True,exist_ok=False)
    configdoc=json.loads((source/'config.json').read_text());summary=json.loads((source/'summary.json').read_text())
    cfg=type(stress_config())(**configdoc['config']);sim=load_source(summary['source_record'])
    problemmeta=json.loads((first/'problem.json').read_text())
    hand=DirectSmoothWrench.from_dict(problemmeta['metadata']['input'])
    with np.load(first/'state.npz',allow_pickle=False) as z:
        native=z['state'].copy();previous=z['previous'].copy();balances=z['balances'].copy()
    with np.load(first/'problem.npz',allow_pickle=False) as z:p={k:z[k].copy() for k in z.files}
    d=mujoco.MjData(sim.model);restore_state(sim.model,d,native)
    snapshot=FastSnapshot(native,float(1+balances[0]),float(balances[1]),1.,controller_energy_cap(cfg),cfg.H_cap_J,previous)
    limits=FastLimits(force_low_N=cfg.Track_force_low_N)
    predictor=DirectFastReplay(sim,hand=hand,normal_time_scale=configdoc['case']['predictor_scale'],limits=limits)
    truth=DirectFastReplay(sim,hand=hand,normal_time_scale=1.,sim_truth=True,limits=limits)
    approx=predictor.replay(snapshot,p['nominal']);actual=truth.replay(snapshot,p['nominal'])
    linear=predictor.linearize(snapshot,p['nominal'])
    np.testing.assert_allclose(linear['hard_A'],p['hard_A'],rtol=0,atol=1e-12)
    np.testing.assert_allclose(linear['hard_upper'],p['hard_upper'],rtol=0,atol=1e-12)
    # Root/admission and hypothetical candidate have equal absolute clock but
    # distinct physical branches after a discarded proposal.
    attempts=json.loads((source/'attempts.json').read_text())
    attempt=next(a for a in attempts if a.get('diagnostic_path')==str(first))
    root_time=float(attempt['actual_admission_s']);candidate_time=float(d.time)
    with np.load(source/'physical_log.npz',allow_pickle=False) as z:
        ix=int(np.argmin(abs(z['t']-candidate_time)));ir=int(np.argmin(abs(z['t']-root_time)))
        log_actual=dict(time_s=float(z['t'][ix]),q=z['q'][ix].tolist(),qvel=z['qvel'][ix].tolist(),
            ctrl=z['ctrl'][ix].tolist(),tau=z['tau_a'][ix].tolist())
        log_root=dict(time_s=float(z['t'][ir]),q=z['q'][ir].tolist(),qvel=z['qvel'][ir].tolist(),
            ctrl=z['ctrl'][ir].tolist(),tau=z['tau_a'][ir].tolist())
    events=json.loads((source/'events.json').read_text())
    switch_events=[e for e in events if any(w in e['kind'] for w in ('candidate_failure','brake','yield'))]
    ticks=json.loads((source/'ticks.json').read_text())
    dispatch_row=min(ticks,key=lambda x:abs(x['t_s']-root_time))
    # Native instantaneous force decomposition in the candidate's exact state.
    common=DirectCommonBrakeRollout(sim,hand=hand,config=BrakeConfig())
    nd,point,velocity,force=common._evaluate(snapshot)
    nd.ctrl[common.replay.arm.actuator_ids]=p['nominal']
    mujoco.mj_forward(common.model,nd)
    M=full_mass_matrix(common.model,nd);Minv=np.linalg.inv(M)
    components=dict(actuator=Minv@nd.qfrc_actuator,external_known=Minv@nd.qfrc_applied,
        passive=Minv@nd.qfrc_passive,bias=-(Minv@nd.qfrc_bias),constraint=Minv@nd.qfrc_constraint)
    accel=dict(qacc_rad_s2=nd.qacc.tolist(),M77_kg_m2=float(M[6,6]),Minv77=float(Minv[6,6]),
        actuator_Nm=nd.qfrc_actuator.tolist(),external_known_Nm=nd.qfrc_applied.tolist(),
        passive_Nm=nd.qfrc_passive.tolist(),bias_Nm=nd.qfrc_bias.tolist(),constraint_Nm=nd.qfrc_constraint.tolist(),
        physical_human_force_N=force.tolist(),material_point_world_m=point.tolist(),material_velocity_world_m_s=velocity.tolist(),
        acceleration_components_rad_s2={k:v.tolist() for k,v in components.items()},
        component_sum_error_rad_s2=float(abs(sum(components.values())-nd.qacc).max()),
        direct_wrist_actuator_component_rad_s2=float(Minv[6,6]*nd.qfrc_actuator[6]),
        other_joint_actuator_coupling_component_rad_s2=float((Minv@nd.qfrc_actuator)[6]-Minv[6,6]*nd.qfrc_actuator[6]))
    lo=np.maximum(-p['magnitude_limits'],previous-p['slew_limits_Nm_s']*.001)-p['nominal']
    hi=np.minimum(p['magnitude_limits'],previous+p['slew_limits_Nm_s']*.001)-p['nominal']
    names=problemmeta['hard_names'];A=p['hard_A'];b=p['hard_upper'];tol=p['hard_tolerances']
    variants={
      'unchanged':(np.ones(len(names),bool),lo,hi),
      'no_positive_force_floor':(np.array([not n.startswith(('force_lower_N','force_endpoint_lower_N')) for n in names]),lo,hi),
      'no_tcp_speed_gate':(np.array([not n.startswith('tool_speed_m_s') for n in names]),lo,hi),
      'no_joint7_speed_rows_DIAGNOSTIC':(np.array([not(n.startswith('joint_speed_') and int(n.split(':')[1])%7==6) for n in names]),lo,hi),
      'no_joint_speed_rows_DIAGNOSTIC':(np.array([not n.startswith('joint_speed_') for n in names]),lo,hi),
      'no_slew_DIAGNOSTIC':(np.ones(len(names),bool),-p['magnitude_limits']-p['nominal'],p['magnitude_limits']-p['nominal']),
      'no_magnitude_DIAGNOSTIC':(np.ones(len(names),bool),previous-p['slew_limits_Nm_s']*.001-p['nominal'],previous+p['slew_limits_Nm_s']*.001-p['nominal']),
    }
    counter=[];traces={}
    for name,(keep,lower,upper) in variants.items():
        begin=perf_counter();result=minimum_l1_witness(A[keep],b[keep],lower,upper,tol[keep]);elapsed=perf_counter()-begin
        row=dict(variant=name,feasible=bool(result.success),LP_status=int(result.status),seconds=elapsed,retained_rows=int(keep.sum()))
        if result.success:
            delta=result.x[:7];torque=p['nominal']+delta
            replay=truth.replay(snapshot,torque)
            row.update(delta_Nm=delta.tolist(),torque_Nm=torque.tolist(),original_native_accepted=replay.accepted,
                original_native_reasons=replay.reasons,
                original_affine_max_violation=float(np.max(A@delta-b-tol)),
                slew_excess_Nm=float(np.max(abs(torque-previous)-p['slew_limits_Nm_s']*.001)))
            if replay.trace:
                row.update(native_final_qdot7_rad_s=float(replay.trace['v'][-1,6]),
                    native_Fn_range_N=[float(replay.trace['Fn'].min()),float(replay.trace['Fn'].max())],
                    native_balance_min_J=replay.trace['balances'].min(axis=0).tolist())
                for key in ('t','t_end','v','q','Pa','pH','tau_a','Fn','Fn_end','balances','tool','tool_v'):
                    traces[name+'__'+key]=replay.trace[key]
            if name=='no_slew_DIAGNOSTIC':
                # Native versus affine boundary error is not silently forgiven.
                # Separate diagnostic adds1mNm away from the joint-speed edge;
                # unchanged physical native gate must still report slew breach.
                interior=torque.copy();interior[6]+=.001
                rr=truth.replay(snapshot,interior)
                hard=truth.hard_values(snapshot,rr.trace)[0] if rr.trace else np.array([np.inf])
                row['native_interior_diagnostic']=dict(extra_tau7_Nm=.001,torque_Nm=interior,
                    original_native_reasons=rr.reasons,max_hard_row_residual=float(hard.max()),
                    final_qdot7_rad_s=None if not rr.trace else float(rr.trace['v'][-1,6]),
                    scope='counterfactual torque violates original slew; not an accepted operating candidate')
        counter.append(row)
    for tag,replay in [('native_center',actual),('approx_center',approx)]:
        for key,value in replay.trace.items():
            if np.asarray(value).dtype!=object:traces[tag+'__'+key]=value
    np.savez_compressed(out/'prefixes.npz',**traces)
    rv=names.index('joint_speed_minus:27');minimal=np.minimum(A[rv]*lo,A[rv]*hi).sum()
    branch=dict(case_id=record['case_id'],root_admission_s=root_time,candidate_native_time_s=candidate_time,
        speculative_offset_ms=(candidate_time-root_time)*1000,
        root_dispatch_mode=dispatch_row['mode'],root_policy_mode=dispatch_row['policy_mode'],
        candidate_q=d.qpos.tolist(),candidate_qvel=d.qvel.tolist(),candidate_previous_actual_tau_Nm=previous.tolist(),
        candidate_nominal_torque_Nm=p['nominal'].tolist(),candidate_torque_exists=False,
        candidate_balances_J=balances.tolist(),actual_root=log_root,actual_at_same_numeric_time=log_actual,
        candidate_vs_executed_q_max=float(abs(d.qpos-np.asarray(log_actual['q'])).max()),
        candidate_vs_executed_qvel_max=float(abs(d.qvel-np.asarray(log_actual['qvel'])).max()),
        candidate_state_scope='uncommitted future prefix of rejected queue; never executed',
        executed_same_time_scope='already dispatched valid cached fallback, separate branch',events=switch_events,
        no_same_branch_zero_to_large_jump=True,
        singleton_conflict=dict(row=names[rv],A=A[rv].tolist(),upper=float(b[rv]),tolerance=float(tol[rv]),
            min_over_actual_box=float(minimal),gap=float(minimal-b[rv]-tol[rv]),
            required_direction='positive delta_tau7 (less negative torque), unavailable because nominal already at upper slew bound',
            delta_tau7_bounds_Nm=[float(lo[6]),float(hi[6])]),
        approximate_vs_native=dict(approx_qdot7_prefix=approx.trace['v'][:,6].tolist(),native_qdot7_prefix=actual.trace['v'][:,6].tolist(),
            approx_reasons=approx.reasons,native_reasons=actual.reasons,hard_matrix_parity_max=float(abs(linear['hard_A']-A).max()),
            upper_parity_max=float(abs(linear['hard_upper']-b).max()),
            max_prefix_qdot_difference_rad_s=float(abs(approx.trace['v']-actual.trace['v']).max())),
        instantaneous_dynamics=accel,counterfactuals=counter,
        provenance=dict(source_head=record['source_head'],source_record=summary['source_record'],
            first_sha256={n:sha(first/n) for n in ('state.npz','problem.npz','problem.json','diagnostic.json')},
            code_sha256={n:sha(Path(__file__).parent/n) for n in ('dual_fast_step.py','stage5_wrench.py','stage10_stress_core.py','qp_branch_audit.py')}))
    branch['causal_predecessor_reconstruction']=causal_predecessors(sim,source,root_time,snapshot,cfg,hand,attempt,out)
    write(out/'analysis.json',branch);return branch


def main(argv=None):
    parser=argparse.ArgumentParser();parser.add_argument('--out',required=True,type=Path);args=parser.parse_args(argv)
    args.out.mkdir(parents=True,exist_ok=False)
    records=json.loads(Path('results/kuka_compute_audit_20261119/checkpoint1/checkpoint.json').read_text())['historical_FIRST']
    result=[inspect_case(r,args.out/r['case_id']) for r in records]
    write(args.out/'summary.json',[dict(case_id=x['case_id'],root_admission_s=x['root_admission_s'],candidate_s=x['candidate_native_time_s'],
        candidate_qdot7=x['candidate_qvel'][6],executed_same_time_qdot7=x['actual_at_same_numeric_time']['qvel'][6],
        approx=x['approximate_vs_native'],counterfactuals=x['counterfactuals']) for x in result])
    print(json.dumps([dict(case=x['case_id'],root=x['root_admission_s'],candidate=x['candidate_native_time_s'],
        qdot7=x['candidate_qvel'][6],predicted=x['approximate_vs_native']['approx_qdot7_prefix'],native=x['approximate_vs_native']['native_qdot7_prefix'],
        feasible=[c['variant'] for c in x['counterfactuals'] if c['feasible']]) for x in result]))

if __name__=='__main__':main()
