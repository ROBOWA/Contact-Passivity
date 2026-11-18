"""Native enlarged-controller transaction admission, without broad subclasses."""
from dataclasses import replace

import numpy as np
import pytest

from kuka_table_sim.stage8_circle import prepare_enlarged_entry,CenteredCircularForceController
from kuka_table_sim.continuous_demo import (
    DemoConfig,ContinuationCache,plan_prefix,activate_hand,state,private_clone,
)
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import (
    RuntimeContactLedger,prepare_batch,commit_batch,BatchRejected,controller_state_hash,
)
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.dual_fast_step import snapshot_signature
from kuka_table_sim.oracle_physics import integration_state
from kuka_table_sim.paid_recovery import PaidRecovery


@pytest.fixture(scope='module')
def enlarged_route():
    sim,_,_=prepare_enlarged_entry(1.25)
    hand=CompositeHand(())
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(4.,1.,.0042,4.,.006),
                                           PaidRecovery(),hand)
    sim.disturbance=sim.power_observer.human.apply
    config=replace(DemoConfig(),circle_scale=1.25,recovery_policy='verified_capture')
    before=(snapshot_signature(state(sim)),controller_state_hash(sim.controller))
    planned,error=plan_prefix(sim,hand,10,[np.array([.1,.00115])]*10,config)
    assert error is None,error
    assert before==(snapshot_signature(state(sim)),controller_state_hash(sim.controller))
    built,error=ContinuationCache().build(sim,hand,planned['commands'],config)
    assert error is None,error
    assert built['cert'].feasible,built['cert'].first_failure
    activate_hand(sim,built['program'])
    return sim,planned,built['cert']


def test_native_enlarged_factory_plan_certificate_and_transaction_match(enlarged_route):
    source,planned,cert=enlarged_route
    actual=private_clone(source,source.power_observer.known_hand)
    before=(snapshot_signature(state(actual)),controller_state_hash(actual.controller),
            actual.n_steps,len(actual.power_observer.rows))
    prepared=prepare_batch(actual,cert,0,10)
    assert before==(snapshot_signature(state(actual)),controller_state_hash(actual.controller),
                    actual.n_steps,len(actual.power_observer.rows))
    result=commit_batch(prepared)
    assert result.fast_steps==10 and result.native_steps==40
    assert result.metadata['all_native_prefixes_bit_identical']
    np.testing.assert_array_equal(integration_state(actual.model,actual.data),
                                   integration_state(planned['branch'].model,planned['branch'].data))
    assert controller_state_hash(actual.controller)==controller_state_hash(planned['branch'].controller)
    assert snapshot_signature(state(actual))==snapshot_signature(cert.snapshots[10])
    for key in ('q','qvel','tau_a','P_a','p_H','task_force','b_E','B_H','ledger_error'):
        np.testing.assert_array_equal(actual.power_observer.arrays()[key],
                                      planned['branch'].power_observer.arrays()[key])
    assert isinstance(actual.controller,CenteredCircularForceController)


def test_unreviewed_enlarged_controller_subclass_is_still_rejected(enlarged_route):
    source,_,cert=enlarged_route
    actual=private_clone(source,source.power_observer.known_hand)
    class UnreviewedController(CenteredCircularForceController):
        pass
    actual.controller.__class__=UnreviewedController
    before=(snapshot_signature(state(actual)),actual.n_steps)
    with pytest.raises(BatchRejected,match='controller'):
        prepare_batch(actual,cert,0,10)
    assert before==(snapshot_signature(state(actual)),actual.n_steps)
    assert not actual.power_observer.rows
