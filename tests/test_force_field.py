"""C Level2 field: algebra, actual native endpoints and sealed dispatch proofs."""
import copy
from dataclasses import replace,asdict
import json
import numpy as np
import pytest
import mujoco

from kuka_table_sim.force_field import (ForceFieldConfig,ForceObservation,velocity_field,
    assemble_objective,quadratic_value,tracking_objective,objective_record,validate_record,canonical)
from kuka_table_sim.dual_candidate_qp import solve_candidate
from kuka_table_sim.dual_fast_step import FastReplay,FastLimits,FastSnapshot,snapshot_signature
from kuka_table_sim.oracle_physics import HumanPort,integration_state,restore_state
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.spring_hand import SmoothHandAnchor,QuinticAnchor
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.demo_runtime import RuntimeContactLedger,prepare_batch,commit_batch,BatchRejected
from kuka_table_sim.paid_recovery import PaidRecovery
from kuka_table_sim.continuous_demo import private_clone,state,plan_prefix,ContinuationCache,Predictor
from kuka_table_sim.stage13_study import GridConfig
from kuka_table_sim.stage9_candidate import realized_candidate


def observation(force=(1.,2.,3.),**kw):
    return ForceObservation(1.,'link4',(.01,.02,.03),force,'fixture-current',**kw)


def solve(H,g,*,form='augmented',omitted=False):
    n=len(g)
    # Competing shaping rows force a nonzero Level1 optimum. Their budget is
    # identical across both Level2 formulations; a large field cannot buy slack.
    A=np.array([[1.,0.],[-1.,0.],[0.,1.]])
    return solve_candidate(np.zeros(n),np.zeros(n),np.ones(n),np.full(n,100.),.1,
        [[0.,1.]],[.35],A,[-2.,-2.,10.],np.ones(3),np.ones(3),H,g=g,
        soft_enabled=np.array([True,True,not omitted]),level2_formulation=form)


def test_shifted_unconstrained_optimum_scaling_and_inactive_recursion():
    H=np.array([[2000.,2.],[2.,5.]])
    g=np.array([-10.,1.])
    r=solve_candidate(np.zeros(2),np.zeros(2),np.full(2,10.),np.full(2,100.),.1,
        [],[],[[0.,0.]],[0.],[1.],[1.],H,g=g,soft_enabled=np.array([False]))
    assert r.solved and r.status!='solved_nominal'
    np.testing.assert_allclose(r.delta,-np.linalg.solve(H,g),atol=1e-8)
    assert r.sigma[0]==0.


def test_constrained_shifted_OSQP_recovery_parity_and_unchanged_primary_budget():
    H=np.diag([3.,2.]);g=np.array([-12.,-8.])
    a=solve(H,g,omitted=True);b=solve(H,g,form='torque_only',omitted=True)
    assert a.solved and b.solved,(a.diagnostics,b.diagnostics)
    np.testing.assert_allclose(a.delta,[1.,.35],atol=2e-7)
    np.testing.assert_allclose(a.delta,b.delta,atol=2e-7)
    assert a.level1_optimum==b.level1_optimum==4.
    assert a.normalized_slack_cost<=4.+1.1e-8
    assert b.diagnostics['kkt_stationarity_inf']<1e-8
    assert abs(b.diagnostics['normalized_duality_gap'])<1e-8


@pytest.mark.parametrize('force',[(0,0,0),(.05,0,0),(0,0,.1)])
def test_entire_cost_removed_inside_deadband(force):
    field=velocity_field(ForceFieldConfig(enabled=True),observation(force))
    H=np.diag([1.,2.]);G=np.arange(6.).reshape(3,2)
    H1,g,c=assemble_objective(H,G,np.ones(3),field)
    np.testing.assert_array_equal(H1,H);np.testing.assert_array_equal(g,[0.,0.]);assert c==0


@pytest.mark.parametrize('force',[(1,2,3),(0,0,-2),(-2,1,.2),(1000,-2000,3000)])
def test_full_world_direction_sign_continuity_and_target_bound(force):
    config=ForceFieldConfig(enabled=True)
    field=velocity_field(config,observation(force));v=np.array(field['target_world_m_s'])
    assert np.linalg.norm(v)<=config.target_speed_m_s
    assert np.dot(v,force)>0
    np.testing.assert_allclose(np.cross(v,force),0.,atol=1e-13)
    assert field['w_effective']>0
    a=velocity_field(config,observation((.100001,0,0)))
    assert 0<a['w_effective']<1e-12
    assert np.linalg.norm(a['target_world_m_s'])<1e-18
    disabled=velocity_field(replace(config,enabled=False),observation(force))
    assert not disabled['active'] and disabled['w_effective']==0


def test_objective_gradient_and_physical_cost():
    rng=np.random.default_rng(49);G=rng.normal(size=(3,7));v0=rng.normal(size=3)
    field=velocity_field(ForceFieldConfig(enabled=True),observation())
    H,g,c=assemble_objective(np.eye(7),G,v0,field);delta=rng.normal(size=7)
    error=v0+G@delta-field['target_world_m_s']
    assert quadratic_value(H,g,delta,c)==pytest.approx(.5*delta@delta+.5*field['w_effective']*(error@error))
    eps=1e-6;gradient=[]
    for j in range(7):
        d=np.eye(7)[j]*eps
        gradient.append((quadratic_value(H,g,delta+d,c)-quadratic_value(H,g,delta-d,c))/(2*eps))
    np.testing.assert_allclose(gradient,H@delta+g,rtol=1e-7,atol=2e-6)


@pytest.fixture(scope='module')
def source():
    sim=make_circle_sim(record=False);sim.advance(sim.steps_for(12.))
    program=CompositeHand((),body='link4',local=(.01,.04,.1))
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(20.,1.,.05,20.,.1),PaidRecovery(),program)
    sim.disturbance=sim.power_observer.human.apply
    return sim


def native_case(source,*,enabled=True,force=True,body='link4',local=(.01,.04,.1)):
    sim=private_clone(source,source.power_observer.known_hand)
    t=float(sim.data.time);d=mujoco.MjData(sim.model);restore_state(sim.model,d,integration_state(sim.model,sim.data))
    mujoco.mj_step1(sim.model,d);port=HumanPort(sim.model,body,local);p,v,*_=port.sample(d,np.zeros(3))
    h=SmoothHandAnchor(QuinticAnchor(p+np.array([.02,-.01,.04]),p+np.array([.02,-.01,.04]),t-1.,2.),
        10.,0.,start=t-.2,ramp=.1,hold=2.,body=body,local=local)
    hand=CompositeHand((h,) if force else (),body=body,local=local)
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(20.,1.,.05,20.,.1),PaidRecovery(),hand)
    sim.disturbance=sim.power_observer.human.apply
    config=GridConfig(force_field=ForceFieldConfig(enabled=enabled),controller_accounting='actuator_work',
        native_force_upper_advisory=False,include_yield_followup=False,yield_s=.08,
        brake_durations_s=(.08,.12,.16,.24,.32),b_E0_J=19.,B_H0_J=.05,H_cap_J=.1)
    if enabled:sim.controller.force_field_config=config.force_field
    limits=FastLimits(force_low_N=None,tool_speed_m_s=None,force_field=config.force_field)
    return sim,hand,config,Predictor(sim,hand=hand,limits=limits,config=config),FastReplay(sim,hand=hand,limits=limits,sim_truth=True)


@pytest.mark.parametrize('body,local',[('link4',(.01,.04,.1)),('link5',(0.,.04,.12))])
def test_endpoint_GH_matches_independent_FD_frame_and_material_point(source,body,local):
    sim,hand,cfg,p,truth=native_case(source,body=body,local=local);s=state(sim);tau=s.previous
    before=integration_state(sim.model,sim.data).copy();linear=p.linearize(s,tau)
    d=mujoco.MjData(p.model);center=linear['center']
    restore_state(p.model,d,center.final_state);mujoco.mj_step1(p.model,d)
    port=HumanPort(p.model,body,local);point,velocity,*_=port.sample(d,np.zeros(3))
    np.testing.assert_array_equal(linear['vH0_plus'],velocity)
    assert not np.array_equal(velocity,center.trace['human_v'][-1])
    # Smaller independent stencil, different from the assembly's .005 Nm.
    G=np.empty((3,7));eps=.001
    for j in range(7):
        delta=np.eye(7)[j]*eps;values=[]
        for sign in [1.,-1.]:
            r=p.replay(s,tau+sign*delta);restore_state(p.model,d,r.final_state);mujoco.mj_step1(p.model,d)
            values.append(port.sample(d,np.zeros(3))[1])
        G[:,j]=(values[0]-values[1])/(2*eps)
    np.testing.assert_allclose(linear['GH'],G,rtol=2e-5,atol=1e-9)
    assert np.linalg.norm(linear['GH'])>0
    np.testing.assert_array_equal(integration_state(sim.model,sim.data),before)


def test_active_nominal_bypass_prevented_and_inactive_native_equivalence(source):
    sim,h,cfg,p,truth=native_case(source);s=state(sim)
    r,row,reason=realized_candidate(sim,s,s.previous,h,np.array([.1,.001]),p,truth)
    assert reason is None and r.accepted,(row,reason)
    assert row['status']=='solved' and not row['cheap_nominal']
    assert row['objective']['field']['active'] and np.linalg.norm(row['objective']['g'])>0
    assert np.max(abs(row['delta_Nm']))>1e-5
    off,hand,c,p,t=native_case(source,enabled=False,force=False)
    on,hand1,c1,p1,t1=native_case(source,force=False)
    a,ra,e=realized_candidate(off,state(off),state(off).previous,hand,[.1,.001],p,t)
    b,rb,e1=realized_candidate(on,state(on),state(on).previous,hand1,[.1,.001],p1,t1)
    assert e is None and e1 is None and ra['status']==rb['status']=='solved_nominal'
    np.testing.assert_array_equal(ra['torque_Nm'],rb['torque_Nm'])
    np.testing.assert_array_equal(a.final_state,b.final_state)
    for key in ('balances','pH','Pa'):np.testing.assert_array_equal(a.trace[key],b.trace[key])


@pytest.mark.parametrize('change',['time','point','provenance','config','objective'])
def test_stale_sample_contract_or_objective_rejected(change):
    cfg=ForceFieldConfig(enabled=True);obs=observation();field=velocity_field(cfg,obs)
    linear=dict(GH=np.ones((3,2)),vH0_plus=np.zeros(3))
    record=objective_record(field,'state',np.zeros(2),linear,np.eye(2))
    if change=='time':obs=replace(obs,time_s=1.001)
    if change=='point':obs=replace(obs,body='link5')
    if change=='provenance':obs=replace(obs,provenance='stale-channel')
    if change=='config':cfg=replace(cfg,weight=2000.)
    if change=='objective':record['g'][0]+=1.
    with pytest.raises(ValueError):validate_record(record,cfg,obs,'state')


def test_saved_replay_carries_linear_term(tmp_path):
    from kuka_table_sim.stage5_feasibility import HardProblem,save_problem,replay_saved_qp
    H=np.eye(2);g=np.array([-1.,2.]);empty=np.empty((0,2))
    problem=HardProblem(np.zeros(2),np.zeros(2),np.full(2,10.),np.full(2,100.),.1,empty,np.empty(0),(),np.empty(0))
    folder=tmp_path/'shifted'
    save_problem(folder,problem,qp_data=dict(soft_A=empty,soft_upper=np.empty(0),normalizers=np.empty(0),slack_weights=np.empty(0),H=H,g=g))
    r=replay_saved_qp(folder);assert r.solved
    np.testing.assert_allclose(r.delta,-g,atol=1e-7)


def test_long_prefix_cannot_claim_active_nominal_optimum(source):
    sim,h,cfg,p,t=native_case(source)
    planned,error=plan_prefix(sim,h,20,[np.array([.1,.001])]*20,cfg,zero_only=True,candidate_fn=realized_candidate)
    assert planned is None and error['stage']=='long_queue_needs_short'


def test_certified_candidate_runtime_parity_and_stale_behavior_rejection(source):
    sim,h,cfg,p,t=native_case(source)
    planned,error=plan_prefix(sim,h,2,[np.array([.1,.001])]*2,cfg,candidate_fn=realized_candidate)
    assert error is None,error
    built,error=ContinuationCache().build(sim,h,planned['commands'],cfg,candidate_rows=planned['rows'])
    assert error is None,error
    cert=built['cert'];before=state(sim)
    prepared=prepare_batch(sim,cert,0,2,policy_modes=['candidate']*2,pending_commands=cert.commands[:2])
    sim.controller.force_field_config=replace(cfg.force_field,weight=2.)
    with pytest.raises(BatchRejected):commit_batch(prepared)
    assert snapshot_signature(state(sim))==snapshot_signature(before)
    sim.controller.force_field_config=cfg.force_field
    result=commit_batch(prepare_batch(sim,cert,0,2,policy_modes=['candidate']*2,pending_commands=cert.commands[:2]))
    assert result.metadata['all_native_prefixes_bit_identical']
    assert snapshot_signature(state(sim))==snapshot_signature(cert.snapshots[2])
    assert all(r['c_T']==r['c_R']==0 for r in result.native_rows)


def test_future_onset_shorts_long_prefix_at_first_active_sample(source):
    sim,h,cfg,p,t=native_case(source,force=False);now=float(sim.data.time)
    d=mujoco.MjData(sim.model);restore_state(sim.model,d,integration_state(sim.model,sim.data));mujoco.mj_step1(sim.model,d)
    port=HumanPort(sim.model,h.body,h.local);point,*_=port.sample(d,np.zeros(3));anchor=point+[.02,-.01,.04]
    episode=SmoothHandAnchor(QuinticAnchor(anchor,anchor,now,1.),10.,0.,
        start=now+.002,ramp=.002,hold=.02,body=h.body,local=h.local)
    hand=CompositeHand((episode,),body=h.body,local=h.local)
    planned,error=plan_prefix(sim,hand,20,[np.array([.1,.001])]*20,cfg,zero_only=True,candidate_fn=realized_candidate)
    assert planned is None and error['stage']=='long_queue_needs_short'
    assert now+.002<error['time_s']<now+.006
    assert float(sim.data.time)==now


def test_active_realization_rechecks_complete_shifted_objective(source,monkeypatch):
    from kuka_table_sim import stage9_candidate as module
    from kuka_table_sim.compliant_yield import apply_torque_limits
    sim,h,cfg,p,t=native_case(source);s=state(sim);nominal=s.previous.copy()
    nominal[0]+=p.limits.slew_Nm_s[0]*.001
    raw=nominal.copy();raw[0]+=5e-9;delta=raw-nominal
    linear=p.linearize(s,nominal);field=p.field_at(s,linear['center'])
    H,g,c,H0=tracking_objective(sim.arm.torque_limit,linear,field)
    A,upper,info=p.local_power_rows(s,nominal,[.1,.001]);sigma=np.maximum(A@delta-upper,0.)
    record=objective_record(field,snapshot_signature(s),nominal,linear,H0)
    record['executed_objective']=quadratic_value(H,g,delta,c)
    row=dict(status='solved',cheap_nominal=False,torque_Nm=raw,delta_Nm=delta,
        nominal_Nm=nominal,delta_peak_Nm=float(abs(delta).max()),slack=sigma,
        affine_soft_A=A,soft_intercepts=upper,soft_model=info,objective=record,
        diagnostics=dict(solver_tolerance=1e-9,torque_tolerance=1e-7,slack_cost_budget=float(sigma.sum())+1e-8,
            level1_optimum=float(sigma.sum()),normalizers=[1.,1.],weights=[1.,1.],soft_tolerances=[1e-8,1e-8]),elapsed_s=0.)
    monkeypatch.setattr(module,'_legacy_candidate',lambda *a,**kw:(t.replay(s,raw),row,None))
    result,row,reason=module.realized_candidate(sim,s,nominal,h,[.1,.001],p,t)
    assert reason is None and result.accepted,row
    evidence=row['actuator_realization'];assert evidence['accepted']
    actual=apply_torque_limits(raw,s.previous,sim.arm.torque_limit,np.array(p.limits.slew_Nm_s),.001)
    assert evidence['raw_tracking_cost']==quadratic_value(H,g,delta)
    assert row['objective']['executed_objective']==quadratic_value(H,g,actual-nominal,c)
    assert np.linalg.norm(g)>0


def test_full3d_fixture_keeps_normal_component_and_policy_defaults(source):
    from kuka_table_sim.full3d_input import make_episode
    cfg=GridConfig(planar_direction_world=(0.,0.,1.),planar_D_Ns_m=0.,
        human_body='link4',human_local=(.01,.04,.1))
    hand,record=make_episode(source,'normal',cfg)
    sample=hand.sample(hand.start+hand.ramp,record['point'],record['velocity'])
    assert sample.force[2]>0 and np.linalg.norm(sample.force[:2])<1e-12
    np.testing.assert_array_equal(hand.K0,120.*np.eye(3))
    assert cfg.tool_speed_m_s is None and cfg.Track_force_low_N is None


@pytest.mark.parametrize('mode,change',[('nominal',None),('candidate','records'),('candidate','config')])
def test_runtime_rejects_wrong_active_mode_or_rebound_records_before_public_commit(source,mode,change):
    sim,h,cfg,p,t=native_case(source)
    planned,error=plan_prefix(sim,h,1,[np.array([.1,.001])],cfg,candidate_fn=realized_candidate);assert error is None
    built,error=ContinuationCache().build(sim,h,planned['commands'],cfg,candidate_rows=planned['rows']);assert error is None
    cert=built['cert'];before=snapshot_signature(state(sim))
    if change=='config':sim.controller.force_field_config=replace(cfg.force_field,weight=2.)
    if change=='records':
        record=json.loads(cert.objective_records[0]);record['field']['observation']['time_s']+=.001
        cert.objective_records=(canonical(record),)
    with pytest.raises(BatchRejected):
        commit_batch(prepare_batch(sim,cert,0,1,policy_modes=[mode],pending_commands=cert.commands[:1]))
    assert snapshot_signature(state(sim))==before


def test_endpoint_map_reuses_existing_fifteen_replays(source,monkeypatch):
    sim,h,cfg,p,t=native_case(source);s=state(sim);calls=[];original=p.replay
    def counted(*a,**kw):calls.append(1);return original(*a,**kw)
    monkeypatch.setattr(p,'replay',counted)
    p.linearize(s,s.previous)
    assert len(calls)==15  # one center plus seven centered pairs, including GH


def test_single_step_dispatch_rejects_stale_field_config_before_advance(source):
    from kuka_table_sim.dual_fast_step import execute_verified_candidate
    sim,h,cfg,p,truth=native_case(source);s=state(sim)
    result=truth.replay(s,s.previous);assert result.accepted
    sim.controller.force_field_config=replace(cfg.force_field,weight=2.)
    before=sim.n_steps
    with pytest.raises(ValueError,match='configuration mismatch'):
        execute_verified_candidate(sim,s,s.previous,result,hand=h)
    assert sim.n_steps==before


def test_native_free_command_objective_matches_represented_torque(source):
    # Deterministic native counterexample to evaluating at raw solver delta.
    # w=1 is a numeric regression fixture; behavioral runs retain default1000.
    sim,h,cfg,p,t=native_case(source)
    field=replace(cfg.force_field,weight=1.)
    sim.controller.force_field_config=field
    p.limits=replace(p.limits,force_field=field);t.limits=replace(t.limits,force_field=field)
    s=state(sim)
    offset=np.array([-.004627224899420219,-.017194992891863704,.010923408276067073,
        -.014223343036811236,-.011988893623830448,-.00017379541050233094,.0026611712505431886])
    nominal=s.previous+offset
    verified,row,reason=realized_candidate(sim,s,nominal,h,[.1,.001],p,t)
    assert reason is None and verified.accepted
    assert row['diagnostics']['level1_optimum']==0.
    assert 'actuator_realization' not in row
    margin=np.array(p.limits.slew_Nm_s)*.001-abs(row['torque_Nm']-s.previous)
    assert margin.min()>.14
    record=row['objective'];assert np.linalg.norm(record['g'])>0
    validate_record(record,field,p.force_observation(s,p.replay(s,nominal)),snapshot_signature(s),row['torque_Nm'])
    assert record['executed_objective']==quadratic_value(record['H'],record['g'],row['torque_Nm']-nominal,record['constant'])
    assert not np.array_equal(row['solver_delta_Nm'],row['torque_Nm']-nominal)
    assert record['raw_solver_objective']!=record['executed_objective']


def test_field_configuration_survives_actual_brake_yield_and_recover_dispatch(source):
    from kuka_table_sim.recover_reference import RecoverCircularForceController
    from kuka_table_sim.dual_supervisor import Mode
    sim,h,cfg,p,t=native_case(source,force=False)
    built,error=ContinuationCache().build(sim,h,np.empty((0,7)),cfg);assert error is None,error
    cert=built['cert'];assert 'Brake' in cert.phases and 'Yield' in cert.phases
    result=commit_batch(prepare_batch(sim,cert,0,len(cert.commands)))
    assert result.metadata['all_native_prefixes_bit_identical']
    assert sim.controller.force_field_config==cfg.force_field
    d,*_=cert._common._evaluate(state(sim))
    sim.controller=RecoverCircularForceController.from_controller(sim.controller,d)
    assert sim.controller.force_field_config==cfg.force_field
    planned,error=plan_prefix(sim,h,1,[np.array([.1,.001])],cfg,mode=Mode.RECOVER,candidate_fn=realized_candidate)
    assert error is None,error
    built,error=ContinuationCache().build(sim,h,planned['commands'],cfg,reference='Recover',candidate_rows=planned['rows'])
    assert error is None,error
    result=commit_batch(prepare_batch(sim,built['cert'],0,1,policy_modes=['nominal'],pending_commands=built['cert'].commands[:1]))
    assert result.metadata['all_native_prefixes_bit_identical']
    assert sim.controller.force_field_config==cfg.force_field
