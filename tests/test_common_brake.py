"""Common actual Brake/Yield trajectory and paired, signed prefix reserves."""
from dataclasses import replace

import mujoco
import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circular_sim
from kuka_table_sim.common_brake import (AugmentedBrakeState,BrakeConfig,
    CommonBrakeRollout,evaluate_quintic,quintic_coefficients,paired_prefix_reserves)
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig
from kuka_table_sim.dual_fast_step import FastSnapshot,snapshot_signature
from kuka_table_sim.oracle_physics import integration_state,restore_state
from kuka_table_sim.spring_hand import AnchorState,SmoothHandAnchor
from kuka_table_sim.compliant_yield import requested_yield_torque,apply_torque_limits


@pytest.fixture(scope='module')
def circular_entry():
    sim=make_circular_sim(record=False)
    observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1))
    sim.power_observer=observer
    sim.advance(sim.steps_for(12.))
    augmented=AugmentedBrakeState.capture(sim,observer.ledger)
    _,point,_,_=CommonBrakeRollout(sim)._evaluate(augmented.snapshot)
    anchor=AnchorState(point+np.array([0.,0.,.005]),np.zeros(3),np.zeros(3))
    hand=SmoothHandAnchor(lambda t:anchor,40.,5.,start=11.,ramp=.1,hold=3.)
    return sim,observer,augmented,hand


@pytest.fixture(scope='module')
def nohand_plan(circular_entry):
    sim,_,state,_=circular_entry
    return CommonBrakeRollout(sim).plan(state)


@pytest.fixture(scope='module')
def active_plan(circular_entry):
    sim,_,state,hand=circular_entry
    return CommonBrakeRollout(sim,hand=hand).plan(state)


def test_signed_nonmonotone_reserves_include_zero_and_not_terminal_net():
    d=np.array([[-.5,.1],[.3,-.2],[.1,.05]])
    np.testing.assert_array_equal(paired_prefix_reserves(d),[.3,.1])
    np.testing.assert_array_equal(paired_prefix_reserves(-np.ones((4,2))),[0.,0.])
    np.testing.assert_array_equal(paired_prefix_reserves(np.zeros((0,2))),[0.,0.])
    with pytest.raises(ValueError):paired_prefix_reserves([[np.nan,0.]])


def test_joint_reference_has_actual_initial_acceleration_and_declared_endpoint():
    q=np.linspace(-.2,.2,7);v=np.linspace(.01,-.01,7);a=np.linspace(.02,-.02,7)
    vf=np.full(7,.001);T=.08;qf=q+.5*T*(v+vf)+T*T*a/12
    c=quintic_coefficients(q,v,a,qf,vf,T)
    for actual,expected in zip(evaluate_quintic(c,0.),[q,v,a]):
        np.testing.assert_allclose(actual,expected,atol=1e-12,rtol=0)
    for actual,expected in zip(evaluate_quintic(c,T),[qf,vf,np.zeros(7)]):
        np.testing.assert_allclose(actual,expected,atol=1e-10,rtol=0)


def test_nominal_common_rollout_isolated_actual_processed_and_finite(nohand_plan,circular_entry):
    sim,observer,state,_=circular_entry;r=nohand_plan
    assert r.feasible,r.first_failure
    assert len(r.commands)==161 and r.phases[0]=='Delay'
    assert r.phases.count('Brake')==80 and r.phases.count('Yield')==80
    assert r.metadata['actual_delay_s']==pytest.approx(.001)
    assert snapshot_signature(AugmentedBrakeState.capture(sim,observer.ledger).snapshot)==snapshot_signature(state.snapshot)
    previous=np.vstack((state.snapshot.previous,r.commands[:-1]))
    assert np.max(abs(r.commands-previous)-np.array(BrakeConfig().limits.slew_Nm_s)*.001)<1e-9
    assert np.max(abs(r.commands)-sim.arm.torque_limit)<1e-9
    assert r.metadata['minimum_balances_J'][0]>0 and r.metadata['minimum_balances_J'][1]>0
    assert r.metadata['ledger_closure_max_J']<1e-10
    assert r.metadata['sim_truth'] and r.metadata['max_positive_p_H_Yield_W']==0.


def test_paired_active_trajectory_reserve_exceeds_terminal_work(active_plan,circular_entry):
    _,_,state,_=circular_entry;r=active_plan
    assert r.feasible,r.first_failure
    np.testing.assert_allclose(r.trace['debit'],state.snapshot.balances-r.trace['balances'],atol=0,rtol=0)
    np.testing.assert_allclose(r.reserves_J,np.maximum(0,r.trace['debit'].max(axis=0)),atol=0,rtol=0)
    assert r.R_H>r.metadata['terminal_net_debits_J'][1]+1e-5
    assert r.metadata['positive_human_work_Brake_J']>0
    assert r.metadata['positive_human_work_Yield_J']==0.
    assert r.metadata['max_positive_p_H_Yield_W']<=BrakeConfig().yield_pH_tolerance_W
    assert r.metadata['handoff_joint_speed_max_rad_s']<BrakeConfig().joint_stop_speed_rad_s
    assert r.metadata['handoff_point_speed_m_s']<.002


def test_pending_commands_are_physically_propagated_before_quintic(circular_entry):
    sim,_,state,_=circular_entry
    delayed=replace(state,pending_commands=np.tile(state.snapshot.previous,(2,1)))
    rollout=CommonBrakeRollout(sim);result=rollout.plan(delayed)
    assert result.feasible,result.first_failure
    assert result.phases[:2]==('Delay','Delay')
    assert result.metadata['actual_delay_s']==pytest.approx(.002)
    assert result.metadata['yield_entry_time_s']==pytest.approx(state.captured_time_s+.082)
    d,*_=rollout._evaluate(result.snapshots[2])
    np.testing.assert_allclose(result.metadata['brake_initial_qdd_rad_s2'],d.qacc,atol=1e-12,rtol=0)


def test_exact_current_state_suffix_replay_is_bitwise_and_paired(active_plan,circular_entry):
    sim,_,_,hand=circular_entry;r=active_plan;index=21
    tail=CommonBrakeRollout(sim,hand=hand).replay_tail(r.snapshots[index],r.commands[index:],r.phases[index:])
    assert tail.feasible,tail.first_failure
    np.testing.assert_array_equal(tail.snapshots[-1].state,r.snapshots[-1].state)
    np.testing.assert_allclose(tail.snapshots[-1].balances,r.snapshots[-1].balances,atol=1e-12,rtol=0)


def test_changed_successor_cannot_blindly_reuse_fixed_yield_torques(nohand_plan,circular_entry):
    sim,_,_,_=circular_entry;r=nohand_plan;index=r.phases.index('Yield')
    old=r.snapshots[index];d=mujoco.MjData(sim.model);restore_state(sim.model,d,old.state)
    d.qvel[1]+=.01
    changed=replace(old,state=integration_state(sim.model,d))
    tail=CommonBrakeRollout(sim).replay_tail(changed,r.commands[index:],r.phases[index:])
    assert not tail.feasible
    assert tail.first_failure['kind']=='stored_fixed_yield_policy_mismatch'
    # Slew saturation can make a few initial actual torques identical despite
    # changed requested damping. The complete suffix is nevertheless rejected
    # before ANY command is dispatched to the real parent simulation.
    assert len(tail.commands)<len(r.commands[index:])


def test_low_initial_human_budget_fails_without_floor_clip(circular_entry):
    sim,_,state,hand=circular_entry
    # Independent budget initialization counterpart, not an in-run refill/reset.
    poor=replace(state,snapshot=replace(state.snapshot,B_H=1e-6))
    result=CommonBrakeRollout(sim,hand=hand).plan(poor)
    assert not result.feasible
    assert result.first_failure['kind']=='human_floor'
    assert np.min(result.trace['balances'][:,1])<0
    assert not result.metadata['lower_floors_clipped']
    assert not result.metadata['full_horizon_completed']


def test_suffix_requires_explicit_terminal_coverage(circular_entry):
    sim,_,state,_=circular_entry;rollout=CommonBrakeRollout(sim)
    for commands in [np.empty((0,7)),state.snapshot.previous[None,:]]:
        result=rollout.replay_tail(state.snapshot,commands)
        assert not result.feasible
        assert result.first_failure['kind']=='missing_terminal_yield_suffix'


def test_first_yield_command_is_same_shared_law(nohand_plan,circular_entry):
    sim,_,_,_=circular_entry;r=nohand_plan;i=r.phases.index('Yield')
    rollout=CommonBrakeRollout(sim);d,*_=rollout._evaluate(r.snapshots[i])
    expected=requested_yield_torque(rollout.model,d,rollout.replay.arm,rollout.yield_config)
    np.testing.assert_array_equal(r.requested_commands[i],expected)
    assert r.metadata['yield_entry_time_s']==pytest.approx(float(d.time))


def test_approximate_model_is_explicit_and_not_simtruth(circular_entry):
    sim,_,state,_=circular_entry
    with pytest.raises(ValueError):CommonBrakeRollout(sim,normal_time_scale=1.05,sim_truth=True)
    result=CommonBrakeRollout(sim,normal_time_scale=1.05,sim_truth=False).plan(state)
    assert not result.metadata['sim_truth']
    assert result.metadata['normal_time_scale']==1.05


def test_augmented_timestamp_and_pending_shape_are_not_silently_accepted(circular_entry):
    sim,_,state,_=circular_entry
    with pytest.raises(ValueError):replace(state,pending_commands=np.zeros((2,6)))
    with pytest.raises(ValueError,match='timestamp'):
        CommonBrakeRollout(sim).plan(replace(state,captured_time_s=state.captured_time_s+.001))


def test_initial_negative_floor_is_reported_even_within_numerical_tolerance(circular_entry):
    sim,_,state,_=circular_entry
    negative=replace(state,snapshot=replace(state.snapshot,B_H=-1e-12))
    result=CommonBrakeRollout(sim).plan(negative)
    assert not result.feasible and len(result.commands)==0
    assert result.first_failure['kind']=='initial_floor_crossing'
    assert result.first_failure['beyond_tolerance'] is False
    assert result.first_failure['balances_J'][1]==-1e-12
    assert result.metadata['yield_entry_time_s'] is None


def test_failed_brake_handoff_never_claims_first_fixed_yield_entry(circular_entry):
    sim,_,state,_=circular_entry
    result=CommonBrakeRollout(sim,config=BrakeConfig(joint_stop_speed_rad_s=0.)).plan(state)
    assert not result.feasible and result.first_failure['kind']=='brake_handoff_not_stopped'
    assert 'Yield' not in result.phases
    assert result.metadata['yield_entry_time_s'] is None
    assert result.metadata['brake_end_time_s']>state.captured_time_s


def test_changed_state_suffix_rechecks_stop_membership_before_correct_yield_law(nohand_plan,circular_entry):
    sim,_,_,_=circular_entry;r=nohand_plan;i=r.phases.index('Yield')-1
    old=r.snapshots[i];d=mujoco.MjData(sim.model);restore_state(sim.model,d,old.state)
    d.qvel[0]=.04  # Within physical speed limits, outside declared stop set.
    changed=replace(old,state=integration_state(sim.model,d))
    rollout=CommonBrakeRollout(sim)
    first=rollout.replay.replay(changed,changed.previous)
    assert first.accepted,first.reasons
    b=first.trace['balances'][-1]
    following=FastSnapshot(first.final_state,float(b[0]+changed.E_min),float(b[1]),
        changed.E_min,changed.E_cap,changed.H_cap,first.trace['tau_a'][-1].copy())
    d,*_=rollout._evaluate(following)
    assert abs(d.qvel).max()>rollout.config.joint_stop_speed_rad_s
    # Recompute exact piY at the changed handoff: old-torque mismatch cannot
    # mask the missing terminal-membership check this regression isolates.
    piY=apply_torque_limits(requested_yield_torque(rollout.model,d,rollout.replay.arm),
        following.previous,rollout.replay.arm.torque_limit,
        np.asarray(rollout.config.limits.slew_Nm_s),rollout.Tf)
    result=rollout.replay_tail(changed,np.array([changed.previous,piY]),['Brake','Yield'])
    assert not result.feasible
    assert result.first_failure['kind']=='brake_handoff_not_stopped'
    assert result.first_failure['source']=='replay_tail'
    assert result.phases==('Brake',) and result.metadata['yield_entry_time_s'] is None


def test_ongoing_yield_suffix_keeps_prior_entry_without_demanding_new_stop(nohand_plan,circular_entry):
    sim,_,_,_=circular_entry;r=nohand_plan;i=r.phases.index('Yield')+5
    rollout=CommonBrakeRollout(sim,config=BrakeConfig(joint_stop_speed_rad_s=0.))
    result=rollout.replay_tail(r.snapshots[i],r.commands[i:],r.phases[i:])
    assert result.feasible,result.first_failure
    assert result.metadata['yield_membership_scope']=='ongoing_yield_requires_prior_entry_coverage'
    assert result.metadata['yield_entry_time_s'] is None
