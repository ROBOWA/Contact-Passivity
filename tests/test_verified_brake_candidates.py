"""Bounded duration choice preserves the original physical and two-bank gates."""
from dataclasses import asdict,replace
import numpy as np
import pytest
from kuka_table_sim.common_brake import BrakeConfig,CommonBrakeRollout,AugmentedBrakeState
from kuka_table_sim.verified_brake_candidates import brake_candidate_configs,select_common_brake
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig
from kuka_table_sim.dual_fast_step import snapshot_signature
from kuka_table_sim.spring_hand import SmoothHandAnchor,AnchorState
from kuka_table_sim.compliant_yield import requested_yield_torque


@pytest.mark.parametrize('values', [(),(.08,.08),(0.,),(-.1,),(float('nan'),),(.0801,),tuple(np.arange(1,10)*.001)])
def test_invalid_candidate_sets_rejected(values):
    with pytest.raises(ValueError):brake_candidate_configs(BrakeConfig(),values)


def test_configs_change_only_brake_duration_and_keep_declared_order():
    base=BrakeConfig(yield_duration_s=.2,initial_delay_steps=2)
    configs=brake_candidate_configs(base,(.16,.08,.12))
    assert [c.brake_duration_s for c in configs]==[.16,.08,.12]
    for c in configs:
        old,new=asdict(base),asdict(c)
        old.pop('brake_duration_s');new.pop('brake_duration_s')
        assert old==new
    assert brake_candidate_configs(base)[0]==base


@pytest.fixture(scope='module')
def source():
    sim=make_circle_sim(record=False)
    sim.power_observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1))
    sim.advance(sim.steps_for(12.))
    state=AugmentedBrakeState.capture(sim,sim.power_observer.ledger)
    common=CommonBrakeRollout(sim);_,p,_,_=common._evaluate(state.snapshot)
    anchor=AnchorState(p+[0,0,.005],np.zeros(3),np.zeros(3))
    hand=SmoothHandAnchor(lambda t:anchor,40.,5.,start=11.,ramp=.1,hold=3.)
    return sim,state,hand


def test_default_family_is_bit_identical_to_legacy_with_one_paired_trace(source):
    sim,state,_=source;before=snapshot_signature(state.snapshot)
    legacy=CommonBrakeRollout(sim).plan(state)
    selected=select_common_brake(sim,state)
    assert selected.feasible and selected.selected_duration_s==.08
    np.testing.assert_array_equal(selected.result.commands,legacy.commands)
    np.testing.assert_array_equal(selected.result.trace['balances'],legacy.trace['balances'])
    np.testing.assert_array_equal(selected.result.reserves_J,legacy.reserves_J)
    np.testing.assert_array_equal(selected.result.reserves_J,
        np.maximum(0,selected.result.trace['debit'].max(axis=0)))
    assert snapshot_signature(AugmentedBrakeState.capture(sim,sim.power_observer.ledger).snapshot)==before


def test_pending_delay_and_fixed_yield_identity_survive_longer_duration(source):
    sim,state,hand=source
    pending=np.tile(state.snapshot.previous,(2,1));initial=pending.copy()
    selected=select_common_brake(sim,replace(state,pending_commands=pending),hand=hand,
        config=BrakeConfig(yield_duration_s=.08),durations_s=(.12,))
    assert selected.feasible,selected.first_failure
    result=selected.result
    assert result.phases.count('Delay')==2 and result.phases.count('Brake')==120
    assert result.metadata['yield_entry_time_s']==pytest.approx(state.captured_time_s+.122)
    np.testing.assert_array_equal(pending,initial)
    i=result.phases.index('Yield');d,*_=selected.common._evaluate(result.snapshots[i])
    np.testing.assert_array_equal(result.requested_commands[i],requested_yield_torque(
        selected.common.model,d,selected.common.replay.arm,selected.common.yield_config))
    assert selected.common.config.joint_stop_speed_rad_s==.03
    assert selected.common.config.limits.force_high_N==15.
    assert selected.common.config.limits.energy_tolerance_J==1e-10


def test_exhausted_candidates_return_no_commands_and_do_not_clip_floors(source):
    sim,state,hand=source
    poor=replace(state,snapshot=replace(state.snapshot,B_H=0.))
    before=snapshot_signature(poor.snapshot)
    selected=select_common_brake(sim,poor,hand=hand,durations_s=(.08,.12))
    assert not selected.feasible and selected.result is None and selected.common is None
    assert len(selected.trials)==2
    assert all(not t['feasible'] and t['first_failure']['kind']=='human_floor' for t in selected.trials)
    assert all(t['minimum_balances_J'][1]<0 for t in selected.trials)
    assert snapshot_signature(poor.snapshot)==before
