"""Exact first-piY input comparison; no edits to the actual source trajectory."""
import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.demo_runtime import batch_commit
from kuka_table_sim.demo_yield_analysis import compare_yield_without_secondary
from kuka_table_sim.dual_fast_step import FastSnapshot,snapshot_signature
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig,KnownHumanForce
from kuka_table_sim.recovery_certificate import RouteIdentity,certify_route


@pytest.fixture(scope='module')
def actual_yield():
    sim=make_circle_sim(record=False);sim.advance(sim.steps_for(12.))
    channel=KnownHumanForce(sim)
    sim.power_observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1),human=channel)
    sim.disturbance=channel.apply
    common=CommonBrakeRollout(sim,config=BrakeConfig(yield_duration_s=.08))
    identity=RouteIdentity.capture(common,hand_trace_id='no-secondary-or-primary',reference_id='analysis-test',pending_id='held')
    cert=certify_route(common,FastSnapshot.capture(sim,sim.power_observer.ledger),np.empty((0,7)),identity=identity)
    assert cert.feasible
    batch_commit(sim,cert,0,len(cert.commands))
    return sim,cert,cert.phases.index('Yield'),sim.power_observer.arrays()


def test_same_entry_identical_input_is_zero_difference_and_source_unchanged(actual_yield):
    sim,cert,cursor,actual=actual_yield
    before=snapshot_signature(FastSnapshot.capture(sim,sim.power_observer.ledger))
    result=compare_yield_without_secondary(sim,cert,cursor,None,actual,horizon_s=.08)
    assert result['actual_minus_without_secondary_peak_m']==0.
    assert result['counterfactual_valid_within_tested_limits']
    assert result['actual_positive_human_work_J']==0.
    assert not result['actual_state_modified']
    assert snapshot_signature(FastSnapshot.capture(sim,sim.power_observer.ledger))==before


def test_partial_or_wrong_entry_actual_coverage_is_not_padded(actual_yield):
    sim,cert,cursor,actual=actual_yield
    with pytest.raises(ValueError,match='FIRST'):
        compare_yield_without_secondary(sim,cert,cursor+1,None,actual,horizon_s=.04)
    partial={key:values[:-1] for key,values in actual.items()}
    with pytest.raises(ValueError,match='timestamp coverage'):
        compare_yield_without_secondary(sim,cert,cursor,None,partial,horizon_s=.08)


def test_actual_trajectory_cannot_be_replaced_by_a_changed_force_or_later_recovery(actual_yield):
    sim,cert,cursor,actual=actual_yield
    altered=dict(actual);altered['human_force']=actual['human_force'].copy()
    altered['human_force'][cursor*4,0]=.1
    with pytest.raises(ValueError,match='human_force'):
        compare_yield_without_secondary(sim,cert,cursor,None,altered,horizon_s=.08)
