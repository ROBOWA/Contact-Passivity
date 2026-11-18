"""One-fast-interval physical replay/admission checks, not a state supervisor.

The strict force/geometry-bound rejection tests below are explicit verifier
injections. They are not claimed as naturally occurring main-demo failures.
"""
from dataclasses import replace
import copy

import mujoco
import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circular_sim
from kuka_table_sim.dual_candidate_qp import solve_candidate
from kuka_table_sim.dual_fast_step import (
    FastLimits,FastReplay,FastSnapshot,execute_verified_candidate,
)
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.oracle_physics import HumanPort,integration_state
from kuka_table_sim.spring_hand import QuinticAnchor,SmoothHandAnchor


@pytest.fixture(scope='module')
def circular_state():
    sim=make_circular_sim(duration=13.,record=False)
    observer=DualLedgerObserver(sim,config=LedgerConfig(20.,1.,.0002,20.,.1))
    sim.power_observer=observer
    sim.advance(sim.steps_for(12.))
    mujoco.mj_step1(sim.model,sim.data)
    nominal=sim.controller.compute(sim.data).copy()
    snapshot=FastSnapshot.capture(sim,observer.ledger)
    hybrid=HybridSnapshot.capture(sim,snapshot.balances,snapshot.previous,np.zeros(7))
    assert sim.controller.circle_start is not None
    assert np.all(snapshot.balances>0)
    return dict(sim=sim,observer=observer,snapshot=snapshot,hybrid=hybrid,nominal=nominal)


def counterpart(fixture):
    actual=fixture['hybrid'].fork(fixture['sim'])
    s=fixture['snapshot']
    actual.power_observer=DualLedgerObserver(actual,
        config=LedgerConfig(s.E_c,s.E_min,s.B_H,s.E_cap,s.H_cap))
    assert np.array_equal(integration_state(actual.model,actual.data),s.state)
    return actual


def known_plateau_hand(fixture,assisting=False):
    sim=fixture['sim'];port=HumanPort(sim.model,'link5',(0.,.04,.12))
    point,velocity,*_=port.sample(sim.data,np.zeros(3))
    assert np.linalg.norm(velocity)>1e-5
    direction=velocity/np.linalg.norm(velocity)
    anchor=point+(1 if assisting else -1)*.005*direction
    return SmoothHandAnchor(QuinticAnchor(anchor,anchor),stiffness=30.,damping=.2,
        start=11.,ramp=.2,hold=4.,body='link5',local=(0.,.04,.12))


def test_matched_replay_isolated_and_matches_explicit_actual_commit(circular_state):
    f=circular_state;s=f['snapshot'];before=integration_state(f['sim'].model,f['sim'].data)
    truth=FastReplay(f['sim'],sim_truth=True)
    replay=truth.replay(s,f['nominal'])
    assert replay.accepted,replay.reasons
    assert replay.sim_truth and truth.model is not f['sim'].model
    assert np.array_equal(before,integration_state(f['sim'].model,f['sim'].data))
    actual=counterpart(f)
    end=execute_verified_candidate(actual,s,f['nominal'],replay)
    np.testing.assert_array_equal(end,replay.final_state)
    a=actual.power_observer.arrays()
    np.testing.assert_allclose(a['E_c']-s.E_min,replay.trace['balances'][:,0],atol=2e-12,rtol=0)
    np.testing.assert_array_equal(a['B_H'],replay.trace['balances'][:,1])
    np.testing.assert_array_equal(a['tau_a'],replay.trace['tau_a'])
    assert np.max(abs(replay.trace['ledger_error']))<1e-11


def test_scripted_hand_force_and_work_match_actual_commit(circular_state):
    f=circular_state;s=f['snapshot'];hand=known_plateau_hand(f)
    replay=FastReplay(f['sim'],hand=hand,sim_truth=True).replay(s,f['nominal'])
    assert replay.accepted,replay.reasons
    assert np.all(replay.trace['pH']>0)
    actual=counterpart(f)
    end=execute_verified_candidate(actual,s,f['nominal'],replay,hand=hand)
    np.testing.assert_array_equal(end,replay.final_state)
    a=actual.power_observer.arrays()
    np.testing.assert_allclose(a['p_H'],replay.trace['pH'],atol=1e-13,rtol=0)
    np.testing.assert_allclose(a['B_H'],replay.trace['balances'][:,1],atol=1e-14,rtol=0)
    assert a['B_H'][-1]<s.B_H


def test_held_candidate_records_its_own_requested_torque(circular_state):
    f=circular_state;s=f['snapshot'];tau=f['nominal'].copy()
    checked=FastReplay(f['sim'],sim_truth=True).replay(s,tau)
    assert checked.accepted,checked.reasons
    actual=counterpart(f)
    original=actual.controller
    stale_request=tau+.123
    original.tau_cmd=stale_request.copy()
    execute_verified_candidate(actual,s,tau,checked)
    recorded=actual.power_observer.arrays()
    np.testing.assert_array_equal(recorded['tau_requested'],np.broadcast_to(tau,recorded['tau_a'].shape))
    np.testing.assert_array_equal(recorded['tau_a'],checked.trace['tau_a'])
    assert actual.controller is original
    np.testing.assert_array_equal(original.tau_cmd,stale_request)


def test_mild_predictor_mismatch_changes_force_and_debit_not_plant(circular_state):
    f=circular_state;s=f['snapshot'];state=integration_state(f['sim'].model,f['sim'].data)
    params=f['sim'].model.pair_solref.copy()
    matched=FastReplay(f['sim'],normal_time_scale=1.)
    mild=FastReplay(f['sim'],normal_time_scale=1.05)
    a=matched.replay(s,f['nominal']);b=mild.replay(s,f['nominal'])
    assert a.accepted and b.accepted
    assert np.max(abs(a.trace['Fn']-b.trace['Fn']))>.01
    assert np.max(abs(a.trace['debit']-b.trace['debit']))>1e-12
    assert matched.model_sha256!=mild.model_sha256
    assert not a.sim_truth and not b.sim_truth
    np.testing.assert_array_equal(params,f['sim'].model.pair_solref)
    np.testing.assert_array_equal(state,integration_state(f['sim'].model,f['sim'].data))
    with pytest.raises(ValueError,match='sim-truth'):
        FastReplay(f['sim'],normal_time_scale=1.05,sim_truth=True)


def test_upper_spill_is_explicit_for_controller_and_human(circular_state):
    f=circular_state;captured=f['snapshot']
    # Narrow cap-boundary injection without adding/refilling captured energy.
    s=replace(captured,E_cap=captured.E_c,H_cap=captured.B_H)
    hand=known_plateau_hand(f,assisting=True)
    velocity=f['sim'].data.qvel.copy();tau=-5.*np.sign(velocity)
    wide=replace(FastLimits(),slew_Nm_s=(1e9,)*7)
    r=FastReplay(f['sim'],hand=hand,limits=wide,sim_truth=True).replay(s,tau)
    assert r.trace
    assert r.trace['Pa'][0]<0 and r.trace['pH'][0]<0
    assert r.trace['spill'][0,0]>0 and r.trace['spill'][0,1]>0
    assert np.all(r.trace['balances'][:,0]<=s.balances[0]+1e-12)
    assert np.all(r.trace['balances'][:,1]<=s.B_H+1e-15)
    dt=f['sim'].timing.timestep
    expected=s.balances-np.cumsum(dt*np.column_stack((r.trace['Pa'],r.trace['pH']))
                                 +r.trace['spill'],axis=0)
    np.testing.assert_allclose(r.trace['balances'],expected,atol=2e-12,rtol=0)
    assert np.max(abs(r.trace['ledger_error']))<1e-11


@pytest.mark.parametrize('account',['controller','human'])
def test_negative_prefix_is_not_clipped_and_is_rejected(circular_state,account):
    f=circular_state;s=f['snapshot'];wide=replace(FastLimits(),slew_Nm_s=(1e9,)*7)
    if account=='controller':
        s=replace(s,E_c=s.E_min+1e-12)
        tau=5.*np.sign(f['sim'].data.qvel);hand=None;index=0
    else:
        s=replace(s,B_H=1e-12)
        tau=f['nominal'];hand=known_plateau_hand(f);index=1
    r=FastReplay(f['sim'],hand=hand,limits=wide,sim_truth=True).replay(s,tau)
    assert not r.accepted and 'energy_prefix' in r.reasons
    assert r.trace['balances'][:,index].min()<0
    assert r.trace['debit'][:,index].max()>s.balances[index]


def test_magnitude_slew_and_geometry_rejection_are_hard(circular_state):
    f=circular_state;s=f['snapshot'];replay=FastReplay(f['sim'],sim_truth=True)
    amp=replay.replay(s,replay.arm.torque_limit+1.)
    assert not amp.accepted and amp.reasons==['torque_magnitude'] and not amp.trace
    tau=s.previous.copy();tau[0]+=1.
    slew=replay.replay(s,tau)
    assert not slew.accepted and 'torque_slew' in slew.reasons
    # Explicit stricter tool-box injection, unrelated to nominal model's bounds.
    strict=replace(FastLimits(),tool_high_m=(.4,.35,.35))
    geometry=FastReplay(f['sim'],limits=strict,sim_truth=True).replay(s,f['nominal'])
    assert not geometry.accepted and 'physical_prefix' in geometry.reasons


def test_solved_qp_can_be_rejected_by_explicit_force_bound_injection(circular_state):
    f=circular_state;n=f['nominal'];s=f['snapshot']
    qp=solve_candidate(n,s.previous,f['sim'].arm.torque_limit,
        np.asarray(FastLimits().slew_Nm_s),f['sim'].timing.control_period,
        np.empty((0,7)),np.empty(0),np.empty((0,7)),np.empty(0),
        np.empty(0),np.empty(0),np.eye(7))
    assert qp.solved
    # Labelled TEST INJECTION: valid stricter band 5..9 N rather than 5..15 N.
    strict=replace(FastLimits(),force_high_N=9.)
    verifier=FastReplay(f['sim'],limits=strict,sim_truth=True)
    checked=verifier.replay(s,qp.torque)
    assert not checked.accepted and 'physical_prefix' in checked.reasons
    actual=counterpart(f);before=integration_state(actual.model,actual.data)
    with pytest.raises(ValueError,match='accepted'):
        execute_verified_candidate(actual,s,qp.torque,checked)
    np.testing.assert_array_equal(before,integration_state(actual.model,actual.data))


def test_commit_rejects_approximate_or_stale_physical_candidate(circular_state):
    f=circular_state;s=f['snapshot'];tau=f['nominal']
    approximate=FastReplay(f['sim']).replay(s,tau)
    assert approximate.accepted and not approximate.sim_truth
    with pytest.raises(ValueError,match='sim-truth'):
        execute_verified_candidate(counterpart(f),s,tau,approximate)
    truth=FastReplay(f['sim'],sim_truth=True).replay(s,tau)
    actual=counterpart(f);actual.data.qpos[0]+=1e-5
    with pytest.raises(ValueError,match='stale candidate snapshot'):
        execute_verified_candidate(actual,s,tau,truth)


def test_commit_rejects_stale_ledger_and_wrong_verified_snapshot(circular_state):
    f=circular_state;s=f['snapshot'];tau=f['nominal']
    truth=FastReplay(f['sim'],sim_truth=True)
    checked=truth.replay(s,tau)
    assert checked.accepted
    actual=counterpart(f);actual.power_observer.ledger.paid_refill(.00001)
    with pytest.raises(ValueError,match='ledger'):
        execute_verified_candidate(actual,s,tau,checked)
    wrong=truth.replay(replace(s,B_H=.01),tau)
    assert wrong.accepted
    with pytest.raises(ValueError,match='snapshot|verification'):
        execute_verified_candidate(counterpart(f),s,tau,wrong)


def test_active_to_inactive_commit_clears_old_force_and_accounts(circular_state):
    f=circular_state;actual=counterpart(f);s=f['snapshot'];tau=f['nominal']
    hand=known_plateau_hand(f)
    active=FastReplay(actual,hand=hand,sim_truth=True).replay(s,tau)
    assert active.accepted
    execute_verified_candidate(actual,s,tau,active,hand=hand)
    next_snapshot=FastSnapshot.capture(actual,actual.power_observer.ledger)
    inactive=FastReplay(actual,hand=None,sim_truth=True).replay(next_snapshot,tau)
    assert inactive.accepted,inactive.reasons
    execute_verified_candidate(actual,next_snapshot,tau,inactive,hand=None)
    assert np.array_equal(actual.data.qfrc_applied,np.zeros(7))
    rows=actual.power_observer.arrays();ci=actual.timing.control_interval
    np.testing.assert_array_equal(rows['p_H'][-ci:],np.zeros(ci))
    np.testing.assert_array_equal(rows['human_force'][-ci:],np.zeros((ci,3)))
    np.testing.assert_allclose(rows['B_H'][-ci:],next_snapshot.B_H,atol=1e-15,rtol=0)
    np.testing.assert_array_equal(integration_state(actual.model,actual.data),inactive.final_state)


def test_independent_mixed_direction_checks_prefix_and_end_velocity_linearization(circular_state):
    f=circular_state;s=f['snapshot'];nominal=f['nominal']
    predictor=FastReplay(f['sim'],normal_time_scale=1.05)
    linear=predictor.linearize(s,nominal,epsilon_Nm=.005)
    # A separate mixed direction and smaller amplitude, not any reused axis stencil.
    delta=np.array([.0007,-.0004,.0006,-.0003,.0002,.0005,-.0002])
    actual=predictor.replay(s,nominal+delta)
    assert actual.accepted,actual.reasons
    energy_rows=np.array([i for i,name in enumerate(linear['hard_names'])
                          if name.startswith('energy_J:')])
    gradients=linear['hard_A'][energy_rows].reshape(
        linear['center'].trace['debit'].shape+(7,))
    predicted=linear['center'].trace['debit']+np.einsum('ijk,k->ij',gradients,delta)
    np.testing.assert_allclose(actual.trace['debit'],predicted,atol=5e-10,rtol=0)
    expected_v=linear['center'].trace['v'][-1]+linear['L']@delta
    np.testing.assert_allclose(actual.trace['v'][-1],expected_v,atol=5e-7,rtol=0)
    expected_tool_change=linear['Jlin']@linear['L']@delta
    actual_tool_change=actual.trace['tool_v'][-1]-linear['center'].trace['tool_v'][-1]
    np.testing.assert_allclose(actual_tool_change,expected_tool_change,atol=1e-7,rtol=0)


def test_verification_is_bound_to_hand_identity_and_actual_model_physics(circular_state):
    f=circular_state;s=f['snapshot'];tau=f['nominal']
    hand=known_plateau_hand(f)
    verified=FastReplay(f['sim'],hand=hand,sim_truth=True).replay(s,tau)
    assert verified.accepted
    different_hand=known_plateau_hand(f)  # same parameters, explicitly distinct instance
    with pytest.raises(ValueError,match='hand/model'):
        execute_verified_candidate(counterpart(f),s,tau,verified,hand=different_hand)
    actual=counterpart(f)
    actual.model=copy.deepcopy(actual.model)  # never mutate the shared warm fixture
    actual.model.pair_solref[actual.model.pair('tip_tabletop').id,0]*=1.01
    before=integration_state(actual.model,actual.data)
    with pytest.raises(ValueError,match='hand/model'):
        execute_verified_candidate(actual,s,tau,verified,hand=hand)
    np.testing.assert_array_equal(before,integration_state(actual.model,actual.data))


def test_last_endpoint_force_has_a_separate_hard_guard_row(circular_state):
    f=circular_state;s=f['snapshot'];replay=FastReplay(f['sim'],sim_truth=True)
    result=replay.replay(s,f['nominal']);assert result.accepted
    injected={k:v.copy() for k,v in result.trace.items()}
    # Explicit trace-unit injection: preceding force evaluations remain valid,
    # but the final committed endpoint alone violates the declared upper force.
    injected['Fn_end'][-1]=replay.limits.force_high_N+.5
    residual,names,_,_=replay.hard_values(s,injected)
    violated=[name for name,value in zip(names,residual) if value>0]
    assert len(violated)==1
    assert violated[0].startswith('force_endpoint_upper_N:')
