"""Independent contracts for exact-state recovery reconstruction/transactions."""
from dataclasses import replace
from types import SimpleNamespace
import copy

import numpy as np
import pytest

from kuka_table_sim.stage8_recovery_anchor import reconstruct_supervisor
from kuka_table_sim.continuous_demo import DemoConfig
from kuka_table_sim.dual_supervisor import Mode


def journal(*,pending=False,simultaneous=False):
    raw=[.12,.003]
    events=[
        dict(event_id='continuous-000001',kind='reserve_received',time=1.,mode='Track',
            terminal_latched=False,order=0,sampled_at=1.,sent_at=1.,available_at=1.,
            theta_sw_J=raw,trajectory_id='initial'),
        dict(event_id='continuous-000002',kind='shaping_step',time=1.2,mode='Track',
            terminal_latched=False,bounded_J=[.10,.002],update_kind='limiter',qp_activation=False),
        dict(event_id='continuous-000003',kind='reserve_scheduled',time=1.21,mode='Yield',
            terminal_latched=False,order=1,sampled_at=1.21,sent_at=1.21,available_at=1.213),
        dict(event_id='continuous-000004',kind='strict_fixed_yield_entry',time=1.205,mode='Yield',
            terminal_latched=False,destination='Yield'),
    ]
    if not pending:
        events.append(dict(event_id='continuous-000005',kind='reserve_received',time=1.213,
            mode='Yield',terminal_latched=False,order=1,sampled_at=1.21,sent_at=1.21,
            available_at=1.213,theta_sw_J=raw,trajectory_id='suffix'))
    events.append(dict(event_id='continuous-000006',kind='actual_balance_sample',time=1.213,
        mode='Yield',terminal_latched=False,b_E_J=.12 if simultaneous else 1.,
        B_H_J=.003 if simultaneous else .004))
    return events


def test_anchor_reconstructs_raw_and_shaped_independently_and_preserves_suspended_clock():
    events=journal(); saved=copy.deepcopy(events)
    m=reconstruct_supervisor(events,DemoConfig())
    assert m.mode==Mode.YIELD and not m._qp_active
    assert m.theta_sw.tolist()==[.12,.003]
    assert m.theta_qp.tolist()==[.10,.002]
    assert m._last_tick==1.213 and m._last_slow_sample==1.21
    assert m._shaping_tick==1.2 and m._shaping_action=='suspended'
    assert m.strict_yield_entry_time==1.205 and m._queue==[]
    assert m.events==saved and events==saved
    assert m.events is not events


def test_anchor_refuses_to_invent_unarchived_pending_packet_reserves():
    with pytest.raises(ValueError,match='unresolved packets'):
        reconstruct_supervisor(journal(pending=True),DemoConfig())


def test_anchor_reconstruction_retains_controller_priority_at_simultaneous_guard():
    m=reconstruct_supervisor(journal(simultaneous=True),DemoConfig())
    assert m._last_guard=='controller'
    # Reconstruction is read-only bookkeeping; it does not synthesize a latch
    # event that was never present in the audited source journal.
    assert not m.terminal_latched and m.mode==Mode.YIELD


def test_anchor_packet_values_do_not_replace_exact_archived_raw_threshold_bits():
    e=journal(); e[-2]['theta_sw_J']=[.015001458317582692,.00115]
    m=reconstruct_supervisor(e,DemoConfig())
    assert np.array_equal(m.theta_sw,np.asarray(e[-2]['theta_sw_J']))
    assert m.reserve.order==1 and m.reserve.available_at==1.213


def test_legacy_recovery_remains_exactly_selectable(monkeypatch):
    from kuka_table_sim import demo_recovery as module
    seen=[]
    def candidate(*args):
        seen.append(args[-1]); return None,dict(stage='original_failure')
    monkeypatch.setattr(module,'_prepare_recovery_candidate',candidate)
    result,failure=module.prepare_recovery(None,None,None,DemoConfig(),None)
    assert result is None and failure['stage']=='original_failure' and len(seen)==1
    assert seen[0].connector_duration_s==1.2 and seen[0].force_ramp_s==1.2
    assert seen[0].pose_capture_s==0. and seen[0].approach_speed_scale==1.


def test_recovery_search_admits_only_whole_candidate_success_and_stops(monkeypatch):
    from kuka_table_sim import demo_recovery as module
    sim,base,manager,cache=object(),object(),object(),object();seen=[]
    def candidate(*args):
        assert args[:3]==(sim,base,manager) and args[4] is cache
        seen.append(args[-1])
        if len(seen)==1:return None,dict(stage='hard_original_plant_force')
        return dict(cert=object(),detail={}),None
    monkeypatch.setattr(module,'_prepare_recovery_candidate',candidate)
    result,failure=module.prepare_recovery(sim,base,manager,
        SimpleNamespace(recovery_policy='verified_capture'),cache)
    assert failure is None and len(seen)==2
    trials=result['detail']['candidate_trials']
    assert [t['accepted'] for t in trials]==[False,True]
    assert trials[0]['first_failure']['stage']=='hard_original_plant_force'
    assert result['detail']['recovery_policy']=='verified_capture'


def test_recovery_exhaustion_is_not_an_accepted_plan(monkeypatch):
    from kuka_table_sim import demo_recovery as module
    seen=[]
    def candidate(*args):
        seen.append(args[-1]);return None,dict(stage='native_force_cap',trial=len(seen))
    monkeypatch.setattr(module,'_prepare_recovery_candidate',candidate)
    result,failure=module.prepare_recovery(None,None,None,
        SimpleNamespace(recovery_policy='verified_capture'),None)
    assert result is None and failure['stage']=='recovery_candidate_search_exhausted'
    assert len(seen)==3 and not any(t['accepted'] for t in failure['candidate_trials'])
    assert failure['first_failure']['trial']==1


def test_rejected_native_trials_cannot_mutate_live_augmented_state(monkeypatch):
    """Actual private-clone path, explicit first-native-test fault injection."""
    from kuka_table_sim import demo_recovery as module
    from kuka_table_sim.circular_reference import make_circle_sim
    from kuka_table_sim.demo_hands import CompositeHand
    from kuka_table_sim.demo_runtime import RuntimeContactLedger,controller_state_hash
    from kuka_table_sim.dual_ledger import LedgerConfig
    from kuka_table_sim.paid_recovery import PaidRecovery
    from kuka_table_sim.dual_supervisor import ReserveMessage
    from kuka_table_sim.recovery_supervisor import RecoverySupervisor
    from kuka_table_sim.oracle_physics import integration_state
    from kuka_table_sim.stage8_recovery_anchor import transaction_fingerprint
    sim=make_circle_sim(record=False);base=CompositeHand(())
    paid=PaidRecovery();paid.observe_contact(0.,False)
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(4.,1.,.0042,4.,.006),paid,base)
    sim.disturbance=sim.power_observer.human.apply
    manager=RecoverySupervisor();manager.mode=Mode.YIELD
    manager._queue=[(.003,1,1,ReserveMessage(1,0.,0.,.003,.1,.002,'pending'))]
    manager._last_tick=0.;manager._last_slow_sample=0.;manager._qp_active=False
    fingerprint=transaction_fingerprint(sim,manager)
    before=(integration_state(sim.model,sim.data).copy(),controller_state_hash(sim.controller),
        copy.deepcopy(sim.power_observer.ledger.__dict__),copy.deepcopy(paid.__dict__),
        copy.deepcopy(manager.__dict__),sim.n_steps,sim.n_control_updates)
    copies=[]
    def reject(checker,snapshot,tau):
        assert checker.model is not sim.model
        copies.append(id(checker.model))
        return SimpleNamespace(accepted=False,reasons=['explicit_test_injected_native_reject'],trace={})
    monkeypatch.setattr(module.FastReplay,'replay',reject)
    cfg=replace(DemoConfig(),recovery_policy='verified_capture')
    result,failure=module.prepare_recovery(sim,base,manager,cfg,None)
    assert result is None and failure['stage']=='recovery_candidate_search_exhausted'
    assert len(copies)==6 # independent truth and mismatched predictor per candidate
    np.testing.assert_array_equal(integration_state(sim.model,sim.data),before[0])
    assert controller_state_hash(sim.controller)==before[1]
    assert vars(sim.power_observer.ledger.state)==vars(before[2]['state'])
    for name in ('work_a','work_h','spill_E','spill_H','refill'):
        assert getattr(sim.power_observer.ledger,name)==before[2][name]
    assert paid.__dict__==before[3]
    assert manager._queue==before[4]['_queue'] and manager.events==before[4]['events']
    for name in ('_last_tick','_last_slow_sample','_qp_active','terminal_latched','mode'):
        assert getattr(manager,name)==before[4][name]
    np.testing.assert_array_equal(manager.theta_qp,before[4]['theta_qp'])
    assert (sim.n_steps,sim.n_control_updates)==before[-2:]
    assert transaction_fingerprint(sim,manager)==fingerprint
