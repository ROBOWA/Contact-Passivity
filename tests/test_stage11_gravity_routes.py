"""Opt-in conservative gravity coordinate through native steps and joint tails.

Sources are a physically reached circular state. Every component explicitly
admits its budget at that state; no in-run reset or imposed trajectory is used.
"""
from dataclasses import replace
import copy
import hashlib
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.common_brake import BrakeConfig,CommonBrakeRollout
from kuka_table_sim.dual_fast_step import FastReplay,FastSnapshot,FastLimits,snapshot_signature,execute_verified_candidate
from kuka_table_sim.dual_ledger import (LedgerConfig,DualLedgerObserver,KnownHumanForce,
    gravity_power,gravity_potential_at_q)
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.oracle_physics import integration_state,restore_state,HumanPort
from kuka_table_sim.recovery_certificate import RouteIdentity,certify_route,rebase_certificate,_settle_cached_accounts
from kuka_table_sim.spring_hand import QuinticAnchor,SmoothHandAnchor
from kuka_table_sim.stage3_supervised_study import prepare_entry,nominal_command


@pytest.fixture(scope='module')
def source():
    sim,snapshot,_=prepare_entry()
    return sim,snapshot


def component(source,mode='gravity_settled'):
    base,entry=source;sim=entry.fork(base);sim.data.qfrc_actuator[:]=entry.previous
    sim.power_observer=DualLedgerObserver(sim,LedgerConfig(4.,1.,.006,9.,.008,mode))
    snapshot=FastSnapshot.capture(sim,sim.power_observer.ledger)
    request,_=nominal_command(sim,snapshot)
    return sim,snapshot,request


def test_default_snapshot_hash_remains_the_archived_formula(source):
    _,s,_=component(source,'actuator_work')
    values=[s.E_c,s.B_H,s.E_min,s.E_cap,s.H_cap]
    expected=hashlib.sha256(s.state.tobytes()+np.array(values,float).tobytes()+s.previous.tobytes()).hexdigest()
    assert snapshot_signature(s)==expected
    assert snapshot_signature(replace(s,controller_accounting='gravity_settled'))!=expected


def test_native_gravity_replay_and_actual_applied_step_match(source):
    sim,s,tau=component(source);truth=FastReplay(sim,sim_truth=True)
    before=integration_state(sim.model,sim.data).copy();r=truth.replay(s,tau)
    assert r.accepted,r.reasons
    np.testing.assert_array_equal(integration_state(sim.model,sim.data),before)
    expected=s.balances-np.cumsum(np.column_stack((
        sim.timing.timestep*r.trace['Pa']-r.trace['delta_U_g_J'],
        sim.timing.timestep*r.trace['pH']))+r.trace['spill'],axis=0)
    np.testing.assert_allclose(r.trace['balances'],expected,atol=2e-15,rtol=0)
    assert np.max(abs(r.trace['ledger_error']))<1e-13
    assert np.max(abs(r.trace['delta_U_g_J']))>1e-8
    execute_verified_candidate(sim,s,tau,r)
    a=sim.power_observer.arrays()
    np.testing.assert_array_equal(a['tau_a'],r.trace['tau_a'])
    np.testing.assert_array_equal(a['delta_U_g_J'],r.trace['delta_U_g_J'])
    np.testing.assert_array_equal(a['b_E'],r.trace['balances'][:,0])
    np.testing.assert_array_equal(a['B_H'],r.trace['balances'][:,1])
    np.testing.assert_array_equal(integration_state(sim.model,sim.data),r.final_state)


def test_physical_trace_unchanged_and_opposite_deltaU_is_signed(source):
    sim,s,tau=component(source);new=FastReplay(sim,sim_truth=True).replay(s,tau)
    old_sim,old,_=component(source,'actuator_work');raw=FastReplay(old_sim,sim_truth=True).replay(old,tau)
    np.testing.assert_array_equal(new.final_state,raw.final_state)
    for key in ('Pa','pH','tau_a','Fn','Fn_end','q','v'):
        np.testing.assert_array_equal(new.trace[key],raw.trace[key])
    assert 'delta_U_g_J' not in raw.trace
    assert np.max(abs(new.trace['balances']-raw.trace['balances']))>1e-8
    d=mujoco.MjData(sim.model);restore_state(sim.model,d,s.state);d.qvel[:]*=-1
    opposite=replace(s,state=integration_state(sim.model,d))
    reverse=FastReplay(sim,sim_truth=True).replay(opposite,tau)
    assert reverse.trace
    assert new.trace['delta_U_g_J'][0]*reverse.trace['delta_U_g_J'][0]<0
    for trace in (new.trace,reverse.trace):
        np.testing.assert_array_equal(trace['W_E_debit_J'],
            sim.timing.timestep*trace['Pa']-trace['delta_U_g_J'])


def test_same_native_step_signed_cap_before_guard_and_no_floor_clip(source):
    sim,s,_=component(source);s=replace(s,E_cap=s.E_c)
    d=mujoco.MjData(sim.model);restore_state(sim.model,d,s.state)
    tau=-5.*np.sign(d.qvel)
    replay=FastReplay(sim,sim_truth=True,limits=replace(FastLimits(),slew_Nm_s=(1e9,)*7))
    result=replay.replay(s,tau);a=result.trace
    assert a and a['Pa'][0]<0 and a['W_E_debit_J'][0]<0
    assert a['spill'][0,0]>0
    assert a['balances'][0,0]==s.balances[0]
    assert a['spill'][0,0]==pytest.approx(-a['W_E_debit_J'][0],abs=1e-15)
    tiny=replace(s,E_c=s.E_min+1e-10,E_cap=9.)
    positive=FastReplay(sim,sim_truth=True,limits=replace(FastLimits(),slew_Nm_s=(1e9,)*7)).replay(tiny,-tau)
    assert positive.trace and np.min(positive.trace['balances'][:,0])<0
    assert not positive.accepted and 'energy_prefix' in positive.reasons


def test_soft_E_offset_and_hard_prefix_FD_use_same_new_coordinate(source):
    sim,s,tau=component(source);new=FastReplay(sim,sim_truth=True)
    old_sim,old,_=component(source,'actuator_work');raw=FastReplay(old_sim,sim_truth=True)
    theta=np.array([.015,.00115]);A,u,info=new.local_power_rows(s,tau,theta)
    Ao,uo,old_info=raw.local_power_rows(old,tau,theta)
    np.testing.assert_array_equal(A,Ao)
    assert abs(info['gravity_power_W'])>1e-4
    assert u[1]-uo[1]==pytest.approx(info['gravity_power_W'],abs=1e-12)
    assert info['controller_residual_power_W']==pytest.approx(info['value'][1],abs=1e-14)
    linear=new.linearize(s,tau);other=raw.linearize(old,tau)
    energy=np.array([name.startswith('energy_J:') for name in linear['hard_names']])
    assert np.max(abs(linear['hard_A'][energy]-other['hard_A'][energy]))>1e-10


@pytest.fixture(scope='module')
def route(source):
    sim,s,_=component(source);common=CommonBrakeRollout(sim,config=BrakeConfig())
    identity=RouteIdentity.capture(common,hand_trace_id='no-hand-stage11',reference_id='held-prefix',pending_id='four-held-requests')
    cert=certify_route(common,s,np.tile(s.previous,(4,1)),identity=identity,
        immediate_brake_indices=[0,4],ledger_independent_policy=True)
    assert cert.feasible,cert.first_failure
    return sim,common,cert


def test_joint_hold_queue_tail_and_paid_rebase_retain_new_account(route):
    _,common,cert=route
    assert all(s.controller_accounting=='gravity_settled' for s in cert.snapshots)
    assert cert.terminal.feasible and cert.metadata['controller_accounting']=='gravity_settled'
    assert cert.phases[:4]==('Recover',)*4 and 'Delay' in cert.phases
    np.testing.assert_array_equal(cert.trace['debit'],cert.snapshots[0].balances-cert.trace['balances'])
    for cursor in (0,3,4,20,len(cert.commands)-1):
        saved=cert.step(cursor,cert.snapshots[cursor],cert.identity)
        fresh=common.replay.replay(cert.snapshots[cursor],cert.commands[cursor])
        np.testing.assert_array_equal(saved.trace['balances'],fresh.trace['balances'])
        np.testing.assert_array_equal(saved.trace['delta_U_g_J'],fresh.trace['delta_U_g_J'])
    s=cert.snapshots[2];post=replace(s,E_c=s.E_c-1e-5,B_H=s.B_H+1e-5)
    paid=rebase_certificate(cert,2,post)
    assert paid.feasible,paid.first_failure
    assert all(x.controller_accounting=='gravity_settled' for x in paid.snapshots)
    actual=common.replay.replay(post,paid.commands[0])
    np.testing.assert_array_equal(paid.trace['balances'][:4],actual.trace['balances'])
    np.testing.assert_array_equal(paid.trace['delta_U_g_J'],cert.trace['delta_U_g_J'][8:])
    assert np.max(abs(paid.trace['ledger_error']))<1e-12


def test_accounting_mode_and_material_point_are_bound_to_coverage(source,route):
    sim,s,tau=component(source);new=FastReplay(sim,sim_truth=True)
    old=replace(s,controller_accounting='actuator_work')
    denied=new.replay(old,tau)
    assert not denied.accepted and denied.reasons==['controller_accounting_mismatch']
    _,common,cert=route
    assert not cert.check_boundary(0,replace(cert.snapshots[0],controller_accounting='actuator_work'),cert.identity).valid
    with pytest.raises(ValueError,match='accounting'):
        rebase_certificate(cert,0,replace(cert.snapshots[0],controller_accounting='actuator_work'))
    local=common.replay.port.local.copy()
    try:
        common.replay.port.local[0]+=.001
        assert not cert.check_boundary(0,cert.snapshots[0],cert.identity).valid
    finally:common.replay.port.local[:]=local
    with pytest.raises(ValueError,match='accounting'):
        RouteIdentity.capture(common,hand_trace_id='no-hand-stage11',reference_id='held-prefix',pending_id='four-held-requests',
            prefix_replay=FastReplay(sim,sim_truth=True,controller_accounting='actuator_work'))
    with pytest.raises(ValueError,match='ΔUg'):
        _settle_cached_accounts({k:v for k,v in cert.trace.items() if k!='delta_U_g_J'},
            cert.snapshots,cert.snapshots[0],common.model.opt.timestep,4)


def test_even_inactive_actual_material_point_must_match_verified_point(source):
    sim,s,tau=component(source);checked=FastReplay(sim,sim_truth=True).replay(s,tau)
    assert checked.accepted
    sim.power_observer.human=KnownHumanForce(sim,None,body='link4',local=(0.,.04,.12))
    before=integration_state(sim.model,sim.data).copy()
    with pytest.raises(ValueError,match='material point'):
        execute_verified_candidate(sim,s,tau,checked)
    np.testing.assert_array_equal(integration_state(sim.model,sim.data),before)


def test_unbound_inactive_channel_is_created_at_the_verified_new_point(source):
    sim,s,tau=component(source);d=mujoco.MjData(sim.model)
    restore_state(sim.model,d,s.state);mujoco.mj_step1(sim.model,d)
    local=(0.,.04,.12);point,*_=HumanPort(sim.model,'link4',local).sample(d,np.zeros(3))
    hand=SmoothHandAnchor(QuinticAnchor(point,point),20.,2.,start=float(d.time)+1.,
        ramp=.1,hold=.1,body='link4',local=local)
    checked=FastReplay(sim,hand=hand,sim_truth=True).replay(s,tau)
    assert checked.accepted and checked.human_material_point==('link4',local)
    execute_verified_candidate(sim,s,tau,checked,hand=hand)
    assert sim.power_observer.human.port.body_name=='link4'
    np.testing.assert_array_equal(sim.power_observer.rows[0]['human_point'],checked.trace['human_point'][0])


@pytest.mark.parametrize('unsupported',['disabled_gravity','automatic_gravcomp'])
def test_new_account_refuses_unverified_gravity_settings_without_changing_legacy(source,unsupported):
    sim,_,_=component(source);sim.model=copy.deepcopy(sim.model)
    if unsupported=='disabled_gravity':
        sim.model.opt.disableflags|=int(mujoco.mjtDisableBit.mjDSBL_GRAVITY)
    else:sim.model.body_gravcomp[sim.model.body('link4').id]=1.
    # Historical mode retains its API; no physical step is applied here.
    assert FastReplay(sim,sim_truth=True,controller_accounting='actuator_work')
    with pytest.raises(ValueError,match='gravity|gravcomp'):
        FastReplay(sim,sim_truth=True)


def test_gravity_power_matches_independent_signed_directional_potential_derivative(source):
    base,entry=source;d=mujoco.MjData(base.model);restore_state(base.model,d,entry.plant)
    mujoco.mj_kinematics(base.model,d);mujoco.mj_comPos(base.model,d)
    q,v=d.qpos.copy(),d.qvel.copy();epsilon=1e-3
    private=mujoco.MjData(base.model)
    forward=gravity_potential_at_q(base.model,q+epsilon*v,data=private)
    backward=gravity_potential_at_q(base.model,q-epsilon*v,data=private)
    finite=(forward-backward)/(2*epsilon)
    assert abs(finite)>1e-5
    assert gravity_power(base.model,d,v)==pytest.approx(finite,rel=1e-7,abs=1e-8)
    assert gravity_power(base.model,d,-v)==pytest.approx(-finite,rel=1e-7,abs=1e-8)


def test_legacy_recovery_fixture_rejects_new_account_before_artifacts_or_dynamics(tmp_path):
    from kuka_table_sim.recovery_study import run_recovery_case
    seed=SimpleNamespace(power_observer=SimpleNamespace(ledger=SimpleNamespace(
        config=SimpleNamespace(controller_accounting='gravity_settled'))))
    out=tmp_path/'never-created'
    with pytest.raises(ValueError,match='legacy recovery fixture.*Stage11 supported runner'):
        run_recovery_case(seed,None,None,out)
    assert not out.exists()
