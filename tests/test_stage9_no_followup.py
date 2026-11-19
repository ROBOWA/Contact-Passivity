"""Optional independent-round input graph retains the full physical backup gate."""
from dataclasses import asdict,dataclass

import numpy as np
import pytest

from kuka_table_sim.common_brake import BrakeConfig
from kuka_table_sim.compliant_yield import requested_yield_torque
from kuka_table_sim.continuous_demo import DemoConfig,ContinuationCache,state,private_clone
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import RuntimeContactLedger,controller_state_hash
from kuka_table_sim.dual_fast_step import snapshot_signature
from kuka_table_sim.dual_ledger import DualLedger,LedgerConfig
from kuka_table_sim.paid_recovery import PaidRecovery
from kuka_table_sim.stage3_supervised_study import prepare_entry


@dataclass(frozen=True)
class ExplicitFollowup(DemoConfig):
    include_yield_followup: bool=True


@pytest.fixture(scope='module')
def seed():
    source,entry,_=prepare_entry();sim=entry.fork(source)
    sim.data.qfrc_actuator[:]=entry.previous;hand=CompositeHand(())
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(4.,1.,.008,9.,.008),PaidRecovery(),hand)
    sim.disturbance=sim.power_observer.human.apply
    cfg=DemoConfig(B_H0_J=.008,H_cap_J=.008,B_target_J=.008,b_E_cap_J=8.,
        brake_strategy='yield_damping',brake_durations_s=(.08,.12,.16,.24,.32,.4),yield_s=2.5)
    return sim,hand,cfg


def fingerprint(sim):
    return (snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,
        sim.n_control_updates,len(sim.power_observer.rows),sim.power_observer.known_hand.fingerprint())


@pytest.fixture(scope='module')
def without(seed):
    sim,hand,cfg=seed;cache=ContinuationCache();before=fingerprint(sim)
    chosen=ExplicitFollowup(**asdict(cfg),include_yield_followup=False)
    built,error=cache.build(sim,hand,np.empty((0,7)),chosen)
    assert error is None,error
    assert before==fingerprint(sim)
    return sim,hand,chosen,cache,built


def test_disabled_followup_keeps_exact_same_input_program_and_no_hidden_onset(without):
    sim,hand,cfg,cache,built=without
    assert built['program'] is hand and built['up_episode'] is None
    assert built['program'].fingerprint()==hand.fingerprint()
    assert built['program'].episodes==()
    cert=built['cert']
    assert cert.identity.hand_trace_id==hand.fingerprint()
    assert cert._common.hand is hand and cert._prefix_replay.hand is hand
    assert not np.any(cert.trace['human_force']) and not np.any(cert.trace['pH'])
    again,error=cache.build(sim,hand,np.empty((0,7)),cfg)
    assert error is None and again is built and cache.hits==1


def test_no_followup_still_has_entire_original_delay_Brake_Yield_horizon_and_floors(without):
    sim,hand,cfg,cache,built=without;c=built['cert'];terminal=c.terminal
    assert c.feasible and terminal.feasible
    assert c.phases.count('Delay')==1
    assert c.phases.count('Brake')==round(built['selected_brake_duration_s']/.001)
    assert c.phases.count('Yield')==2500
    assert terminal.metadata['full_horizon_completed']
    assert terminal.metadata['handoff_joint_speed_max_rad_s']<=.03
    assert terminal.metadata['max_positive_p_H_Yield_W']<=1e-7
    assert terminal.metadata['brake_strategy']=='yield_damping'
    assert c._common.config.yield_duration_s==2.5
    assert c._common.config.joint_stop_speed_rad_s==BrakeConfig().joint_stop_speed_rad_s==.03
    assert c.trace['balances'].min()>=0
    assert c.trace['balances'][:,0].max()<=8. and c.trace['balances'][:,1].max()<=.008
    assert c.trace['Fn'].max()<=15.
    assert np.linalg.norm(c.trace['tool_v'],axis=1).max()<=.2
    assert abs(c.trace['v']).max()<=2.
    assert abs(c.trace['ledger_error']).max()<1e-12
    np.testing.assert_array_equal(c.remaining_reserves(0),np.maximum(0.,
        (c.snapshots[0].balances-c.trace['balances']).max(axis=0)))


def test_no_followup_brake_and_Yield_use_the_unchanged_fixed_torque_law(without):
    sim,hand,cfg,cache,built=without;c=built['cert'];common=c._common
    # Inspect actual stopped-entry boundary and samples throughout both modes.
    positions=[k for k,p in enumerate(c.phases) if p in ('Brake','Yield')]
    selected=sorted(set(positions[::137]+[positions[-1],c.phases.index('Yield')]))
    for k in selected:
        d,*_=common._evaluate(c.snapshots[k])
        expected=requested_yield_torque(common.model,d,common.replay.arm,common.yield_config)
        np.testing.assert_array_equal(c.requested_commands[k],expected)


def test_default_and_explicit_true_keep_legacy_added_input_and_native_trace_bitwise(seed):
    sim,hand,cfg=seed;before=fingerprint(sim);cache=ContinuationCache()
    default,error=cache.build(sim,hand,np.empty((0,7)),cfg)
    assert error is None,error
    explicit,error=cache.build(sim,hand,np.empty((0,7)),ExplicitFollowup(**asdict(cfg),include_yield_followup=True))
    assert error is None,error
    assert default['up_episode'] is not None and explicit['up_episode'] is not None
    assert len(default['program'].episodes)==len(hand.episodes)+1
    assert default['program'].fingerprint()==explicit['program'].fingerprint()
    np.testing.assert_array_equal(default['cert'].commands,explicit['cert'].commands)
    for key,value in default['cert'].trace.items():
        np.testing.assert_array_equal(value,explicit['cert'].trace[key])
    assert before==fingerprint(sim)


def test_flag_is_bound_into_cache_key_and_returns_distinct_input_certificates(seed):
    sim,hand,cfg=seed;cache=ContinuationCache()
    no=ExplicitFollowup(**asdict(cfg),include_yield_followup=False)
    yes=ExplicitFollowup(**asdict(cfg),include_yield_followup=True)
    a,error=cache.build(sim,hand,np.empty((0,7)),no);assert error is None,error
    b,error=cache.build(sim,hand,np.empty((0,7)),yes);assert error is None,error
    assert cache.misses==2 and cache.hits==0
    assert a is not b and a['up_episode'] is None and b['up_episode'] is not None
    assert a['cert'].identity.hand_trace_id!=b['cert'].identity.hand_trace_id


def test_disabling_extra_input_does_not_admit_unfunded_first_physical_prefix(seed):
    original,hand,cfg=seed;sim=private_clone(original,hand)
    sim.power_observer.ledger=DualLedger(LedgerConfig(1.,1.,.008,9.,.008))
    no=ExplicitFollowup(**asdict(cfg),include_yield_followup=False);before=fingerprint(sim)
    built,error=ContinuationCache().build(sim,hand,np.empty((0,7)),no)
    assert built is None and error is not None
    assert error['stage']=='joint_brake_candidate_search_exhausted'
    assert all(not t['accepted'] for t in error['trials'])
    assert all(t['first_failure']['stage']=='joint_prefix_termination' for t in error['trials'])
    assert before==fingerprint(sim)
