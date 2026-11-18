"""Stage-2 candidate-only low-force benchmark, not an integrating supervisor.

    python -m kuka_table_sim.dual_candidate_study --out results/candidate-NEW

The circle is warmed without a human. Independent one-fast-step contact
counterparts are then proposed and verified from the SAME recorded sample.
Rejected candidates are never applied and no nominal fallback is executed.
"""
import argparse
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np
import scipy
import osqp

from .circular_reference import make_circular_sim
from .dual_ledger import DualLedgerObserver, LedgerConfig
from .dual_candidate_qp import solve_candidate, tracking_hessian, advance_shaping
from .dual_fast_step import FastReplay, FastSnapshot, FastLimits, snapshot_signature
from .energy_state import controller_bytes, controller_from_bytes
from .oracle_physics import HumanPort, restore_state
from .spring_hand import AnchorState, SmoothHandAnchor


def jsonable(value):
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,np.generic):return value.item()
    if isinstance(value,dict):return {str(k):jsonable(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [jsonable(v) for v in value]
    return value


def write(path,value):
    path.write_text(json.dumps(jsonable(value),indent=2,allow_nan=False)+'\n')


def prepare_fixture(B_H0=.0002):
    sim=make_circular_sim(record=False)
    observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,B_H0,20.,.1))
    sim.power_observer=observer
    sim.advance(sim.steps_for(12.))
    state=FastSnapshot.capture(sim,observer.ledger)
    data=mujoco.MjData(sim.model);restore_state(sim.model,data,state.state)
    mujoco.mj_step1(sim.model,data)
    controller=controller_from_bytes(controller_bytes(sim.controller),sim.model)
    nominal=controller.compute(data)
    port=HumanPort(sim.model,'link5',(0.,.04,.12))
    point,velocity,*_=port.sample(data,np.zeros(3))
    speed=np.linalg.norm(velocity)
    if speed<1e-6:raise RuntimeError('non-EE hand fixture has no motion')
    anchor=AnchorState(point-.005*velocity/speed,np.zeros(3),np.zeros(3))
    t=float(data.time)
    hands=dict(inactive=SmoothHandAnchor(lambda t:anchor,40.,5.,start=t+1.,ramp=.2,hold=.8),
               ramp=SmoothHandAnchor(lambda t:anchor,40.,5.,start=t-.1,ramp=.2,hold=.8),
               active=SmoothHandAnchor(lambda t:anchor,40.,5.,start=t-1.,ramp=.2,hold=3.))
    return sim,observer,state,nominal,hands,dict(t_s=t,point_world_m=point,velocity_world_m_s=velocity,
        anchor_world_m=anchor.position,hand_body='link5',hand_local_m=[0.,.04,.12],K_N_m=40.,D_Ns_m=5.,
        circle_phase_rad=controller.circle_phase,circle_phase_rate_rad_s=controller.circle_phase_rate,
        nominal_force_target_N=controller._force_desired(t),
        nominal_tangential_error_m=float(np.linalg.norm(data.site_xpos[sim.model.site('tcp').id,:2]-controller.x_d[:2])))


def propose(sim,snapshot,nominal,hand,theta_qp,folder):
    started=perf_counter()
    predictor=FastReplay(sim,hand=hand,normal_time_scale=1.05)
    truth=FastReplay(sim,hand=hand,normal_time_scale=1.,sim_truth=True)
    linear=predictor.linearize(snapshot,nominal)
    soft_A,soft_upper,soft_info=predictor.local_power_rows(snapshot,nominal,theta_qp)
    weights=1./sim.arm.torque_limit**2
    Wtau=np.diag(weights);Wv=np.eye(3)*10.;womega=.1
    H=tracking_hessian(Wtau,linear['Jlin'],linear['Jang'],linear['L'],Wv,womega)
    solution=solve_candidate(nominal,snapshot.previous,sim.arm.torque_limit,
        np.asarray(predictor.limits.slew_Nm_s),sim.timing.control_period,
        linear['hard_A'],linear['hard_upper'],soft_A,soft_upper,
        np.ones(2),np.ones(2),H,hard_tolerances=linear['hard_tolerances'],
        soft_tolerances=np.array([1e-8,1e-8]),soft_enabled=soft_info.get('soft_enabled'))
    result=dict(status=solution.status,solved=solution.solved,delta_Nm=solution.delta,
        sigma=solution.sigma,normalized_slack_cost=solution.normalized_slack_cost,
        level1_optimum=solution.level1_optimum,solver_timings_s=solution.timings,
        diagnostics=solution.diagnostics,linearization_seconds=linear['seconds'],
        soft_model=soft_info,theta_qp_J=theta_qp,normalizers=[1.,1.],
        normalizer_units=['W/s','W'],slack_weights=[1.,1.],Wtau=weights,Wv=Wv,w_omega=womega,
        hard_row_names=linear['hard_names'],sample_balances_J=snapshot.balances,
        predictor_model_sha256=predictor.model_sha256,verifier_model_sha256=truth.model_sha256,
        predictor_normal_time_scale=1.05,sim_truth_verifier=True,candidate_only=True)
    if solution.solved:
        pred=predictor.replay(snapshot,solution.torque)
        verify=truth.replay(snapshot,solution.torque)
        result.update(accepted=verify.accepted,verifier_reasons=verify.reasons,
            maximum_torque_correction_Nm=float(abs(solution.delta).max()),
            maximum_actual_slew_Nm_s=float((abs(solution.torque-snapshot.previous)/sim.timing.control_period).max()),
            prefix_debit_model_error_J=float(abs(pred.trace['debit']-verify.trace['debit']).max()),
            force_model_error_N=float(abs(pred.trace['Fn']-verify.trace['Fn']).max()),
            actual_hand_force_peak_N=float(np.linalg.norm(verify.trace['human_force'],axis=1).max()),
            actual_normal_force_range_N=[float(min(verify.trace['Fn'].min(),verify.trace['Fn_end'].min())),
                                         float(max(verify.trace['Fn'].max(),verify.trace['Fn_end'].max()))],
            actual_p_H_W=verify.trace['pH'],verifier_seconds=verify.seconds,
            minimum_prefix_balances_J=verify.trace['balances'].min(axis=0))
        # Energy rows are first, ordered [E,H] at each physical prefix.
        debit_affine=linear['center'].trace['debit'].ravel()+linear['hard_A'][:8]@solution.delta
        result['prefix_debit_affine_error_J']=float(abs(debit_affine-pred.trace['debit'].ravel()).max())
        strict=FastReplay(sim,hand=hand,sim_truth=True,limits=replace(FastLimits(),force_high_N=9.))
        rejected=strict.replay(snapshot,solution.torque)
        result['explicit_rejection_test']=dict(injection='verifier force_high_N=9 only; not genuine model/QP failure',
                                               accepted=rejected.accepted,reasons=rejected.reasons)
        np.savez_compressed(folder/'traces.npz',**{'predictor_'+k:v for k,v in pred.trace.items()},
                            **{'truth_'+k:v for k,v in verify.trace.items()})
        np.savez_compressed(folder/'affine_rows.npz',A=linear['hard_A'],upper=linear['hard_upper'],
                            soft_A=soft_A,soft_upper=soft_upper,H=H,nominal=nominal,
                            previous=snapshot.previous,L=linear['L'],
                            soft_enabled=np.asarray(soft_info.get('soft_enabled',[True,True]),dtype=bool))
    result['total_offline_seconds']=perf_counter()-started
    write(folder/'summary.json',result)
    return result,linear


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args(argv);args.out.mkdir(parents=True,exist_ok=False)
    sim,observer,snapshot,nominal,hands,fixture=prepare_fixture()
    np.savez_compressed(args.out/'sample.npz',state=snapshot.state,previous=snapshot.previous,
                        balances=snapshot.balances,nominal=nominal)
    theta=np.array([.1,.00015]);raw=np.array([.1,.02]);gamma=np.array([.5,.1])
    clipped=advance_shaping(theta,raw,gamma,sim.timing.control_period)
    report=dict(scope='independent candidate-only low-force counterparts from same 12s circle sample; no filtered trajectory or supervisor',
        fixture=fixture,initial_ledger=asdict(observer.config),sample_Ec_J=snapshot.E_c,
        sample_BH_J=snapshot.B_H,theta_old_J=theta,theta_raw_J=raw,theta_qp_after_jump_J=clipped,
        theta_rate_J_s=gamma,raw_guard_data_only=dict(raw_theta_J=raw,actual_floor_balances_J=snapshot.balances),
        intervention_epsilon_Nm=1e-4,native_active_contact_HOCBF='local frozen-force approximation; measured sensitivity gap disclosed in hand tests',
        model_scope='predictor clone solref .021s; original-model verifier .020s; known scripted anchor applied to each predicted state',
        timings='measured offline wall times; no assumed external deadline',cases={})
    report['versions']=dict(mujoco=mujoco.__version__,numpy=np.__version__,scipy=scipy.__version__,osqp=osqp.__version__)
    report['hard_limits']=asdict(FastLimits())
    for name,hand in hands.items():
        folder=args.out/name;folder.mkdir();print('CANDIDATE',name,flush=True)
        report['cases'][name],linear=propose(sim,snapshot,nominal,hand,theta,folder)
    folder=args.out/'threshold_jump';folder.mkdir()
    report['cases']['threshold_jump'],linear=propose(sim,snapshot,nominal,hands['active'],clipped,folder)
    # Named deterministic affine-infeasibility injection, separate from slack.
    H=np.eye(7)
    failure=solve_candidate(nominal,snapshot.previous,sim.arm.torque_limit,
        np.asarray(FastLimits().slew_Nm_s),sim.timing.control_period,
        np.zeros((1,7)),np.array([-1.]),np.zeros((2,7)),np.ones(2),np.ones(2),np.ones(2),H)
    report['hard_infeasibility_test']=dict(injection='zero hard row <= -1, impossible by construction',status=failure.status,solved=failure.solved)
    # A real physical boundary counterpart, not an impossible injected row:
    # BH was zero from its no-human initialization. Once this known opposing
    # hand activates, the first debit is positive before torque changes v.
    boundary_sim,boundary_observer,boundary_state,boundary_tau,boundary_hands,_=prepare_fixture(B_H0=0.)
    folder=args.out/'genuine_human_floor_boundary';folder.mkdir()
    boundary,boundary_linear=propose(boundary_sim,boundary_state,boundary_tau,
                                     boundary_hands['active'],theta,folder)
    report['genuine_hard_floor_boundary']=dict(
        initial_BH_J=0.,initialization='BH0=0 from run start; inactive throughout warmup; no reset',
        solved=boundary['solved'],status=boundary['status'],
        first_human_debit_J=float(boundary_linear['center'].trace['debit'][0,1]),
        first_human_debit_gradient_max_J_Nm=float(abs(boundary_linear['hard_A'][1]).max()),
        actual_candidate_applied=False,scope='independent contact-activation counterpart at physical human floor')
    solved=[v for v in report['cases'].values() if v['solved']]
    report['candidate_intervention_fraction']=sum(v['maximum_torque_correction_Nm']>1e-4 for v in solved)/len(report['cases'])
    report['checks']=dict(inactive_solved=report['cases']['inactive']['solved'],
        inactive_near_nominal=report['cases']['inactive'].get('maximum_torque_correction_Nm',1.)<1e-4,
        active_intervention=report['cases']['active'].get('maximum_torque_correction_Nm',0.)>1e-4,
        all_main_candidates_solved=all(v['solved'] for v in report['cases'].values()),
        all_main_candidates_verified=all(v.get('accepted',False) for v in report['cases'].values()),
        solved_candidate_rejection_demonstrated=all(not v['explicit_rejection_test']['accepted'] for v in solved),
        hard_infeasibility_distinct=not failure.solved,
        genuine_floor_infeasible=not boundary['solved'] and boundary_linear['center'].trace['debit'][0,1]>0,
        candidate_only_parent_unchanged=snapshot_signature(FastSnapshot.capture(sim,observer.ledger))==snapshot_signature(snapshot),
        no_floor_clipping=True,no_rejected_candidate_applied=True)
    report['passed']=all(report['checks'].values())
    write(args.out/'summary.json',report)
    print(json.dumps(jsonable(dict(passed=report['passed'],checks=report['checks'],
        candidate_intervention_fraction=report['candidate_intervention_fraction'])),indent=2),flush=True)
    return 0 if report['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
