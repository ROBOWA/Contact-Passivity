"""Pure contract/clock/guard tests: they do not manufacture physical feasibility."""
from dataclasses import replace

import numpy as np
import pytest

from kuka_table_sim.dual_supervisor import (
    ContinuationRef, ContinuationVerification, DualSupervisor, Mode,
    ReserveMessage, SettledBalances, SupervisorConfig, YieldEntryVerification,
)


def message(order=1, sample=0., available=None, R_E=.1, R_H=.01):
    return ReserveMessage(order,sample,sample,sample if available is None else available,
                          R_E,R_H,f'rollout-{order}')


def valid(ref, now, signature):
    return ContinuationVerification(True,signature,now,now+.1,True,True,True,
                                    command_suffix={'verified_suffix':ref.identifier})


def manager(config=None):
    s=DualSupervisor(config or SupervisorConfig())
    ref=ContinuationRef('initial','s0',0.,payload={'commands':'test-contract-only'})
    decision=s.initialize(0.,message(),ref,'s0',valid)
    assert decision.failure is None and not decision.qp_allowed
    return s


def entry(now=0.001,signature='yield-state',**kw):
    values=dict(state_signature=signature,checked_at=now,policy_id='fixed-compliant-yield-v1',
                feasible=True,physical_checked=True,both_accounts_checked=True,
                slew_checked=True,max_positive_p_H_W=0.,horizon_s=.1)
    values.update(kw)
    return YieldEntryVerification(**values)


def enter_normal_yield():
    s=manager()
    first=s.fast_tick(0.,SettledBalances(0.,1.,.001),'s0',valid)
    assert first.mode=='Brake' and not first.terminal_latched
    second=s.finish_brake(.001,'yield-state',entry())
    assert second.mode=='Yield'
    return s


def test_valid_initial_continuation_and_same_time_actual_balances_before_qp():
    s=manager()
    d=s.fast_tick(0.,SettledBalances(0.,1.,.1),'s0',valid)
    assert d.qp_allowed and d.mode=='Track' and d.dispatch is None
    assert d.theta_sw_J==(.101,.01001)
    assert d.theta_qp_J==pytest.approx(d.theta_sw_J)
    assert d.qp_activation and d.shaping_update=='activation_init'
    assert s.events[-1]['kind']=='guards_pass_ready_for_qp'


def test_missing_or_partial_physical_continuation_cannot_initialize_from_reserve():
    s=DualSupervisor()
    partial=lambda ref,t,sig: replace(valid(ref,t,sig),terminal_checked=False)
    d=s.initialize(0.,message(),ContinuationRef('x','s0',0.),'s0',partial)
    assert d.mode=='Halted' and 'incomplete' in d.failure
    assert not d.qp_allowed and d.dispatch is None


def test_guard_requires_actual_same_timestamp_and_fixed_fast_clock():
    s=manager()
    with pytest.raises(ValueError,match='same-time'):
        s.fast_tick(0.,SettledBalances(.001,1.,.1),'s0',valid)
    s.fast_tick(0.,SettledBalances(0.,1.,.1),'s0',valid)
    with pytest.raises(ValueError,match='distinct'):
        s.fast_tick(0.,SettledBalances(0.,1.,.1),'s0',valid)
    with pytest.raises(ValueError,match='distinct'):
        s.fast_tick(.002,SettledBalances(.002,1.,.1),'s0',valid)


def test_paired_reserve_update_is_atomic_with_separate_joule_margins():
    s=manager(SupervisorConfig(eta_E_J=.3,eta_H_J=.007))
    assert s.receive_reserve(message(2,.001,R_E=.5,R_H=.02),.001)
    assert np.array_equal(s.theta_sw,np.array([.8,.027]))
    before=s.theta_sw.copy()
    with pytest.raises(ValueError):message(3,.002,R_E=-1.,R_H=999)
    assert np.array_equal(before,s.theta_sw)


def test_scheduled_latency_huge_raw_jump_preempts_qp_despite_slow_shaping():
    s=manager()
    s.schedule_reserve(message(2,.001,available=.0025,R_E=100.,R_H=100.),.001)
    for t in [0.,.001,.002]:
        d=s.fast_tick(t,SettledBalances(t,1.,1.),f's-{t}',valid)
        assert d.qp_allowed and d.reserve_order==1
    old=s.theta_qp.copy()
    d=s.fast_tick(.003,SettledBalances(.003,1.,1.),'s3',valid)
    assert d.mode=='Brake' and d.guard=='controller' and d.terminal_latched
    assert not d.qp_allowed and d.dispatch
    assert d.theta_sw_J[0]>100 and d.theta_qp_J[0]<d.theta_sw_J[0]
    np.testing.assert_array_equal(np.asarray(d.theta_qp_J),old)
    assert not d.qp_activation and d.shaping_update=='suspended'
    received=[e for e in s.events if e['kind']=='reserve_received'][-1]
    assert received['time']==.003 and received['available_at']==.0025
    assert received['age_s']==pytest.approx(.002)
    event=[e for e in s.events if e['kind']=='controller_guard_terminal_latch'][-1]
    assert event['both_near'] is True


def test_lower_send_order_and_older_samples_are_never_replayed_over_new_reserve():
    s=manager()
    assert s.receive_reserve(message(4,.004,R_E=.3,R_H=.03),.004)
    before=s.theta_sw.copy()
    assert not s.receive_reserve(message(3,.005,R_E=999,R_H=999),.005)
    assert not s.receive_reserve(message(5,.003,R_E=999,R_H=999),.005)
    assert not s.receive_reserve(message(4,.004,R_E=999,R_H=999),.005)
    assert np.array_equal(s.theta_sw,before) and s.reserve.order==4


def test_early_or_expired_messages_do_not_change_raw_thresholds():
    s=manager()
    before=s.theta_sw.copy()
    assert not s.receive_reserve(message(2,.001,available=.01),.005)
    assert not s.receive_reserve(message(2,.001),.1)
    assert np.array_equal(s.theta_sw,before)


def test_stale_latest_reserve_forces_verified_brake_not_more_qp():
    s=manager(SupervisorConfig(max_reserve_age_s=.0005))
    assert s.fast_tick(0.,SettledBalances(0.,1.,.1),'s0',valid).qp_allowed
    d=s.fast_tick(.001,SettledBalances(.001,1.,.1),'s1',valid)
    assert d.mode=='Brake' and d.dispatch and not d.qp_allowed
    assert any(e['kind']=='reserve_expired_brake' for e in s.events)


def test_controller_priority_when_both_near_and_permanent_terminal_destination():
    s=manager()
    d=s.fast_tick(0.,SettledBalances(0.,.05,.001),'s0',valid)
    assert d.guard=='controller' and d.terminal_latched and s.destination==Mode.TERMINAL_YIELD
    assert s.terminal_latch_time==0.
    y=s.finish_brake(.001,'yield-state',entry())
    assert y.mode=='TerminalYield' and y.yield_policy_id=='fixed-compliant-yield-v1'
    s.receive_reserve(message(2,.001,R_E=0.,R_H=0.),.001)
    d=s.fast_tick(.001,SettledBalances(.001,10.,1.,p_H_max_W=0.),'yield-state',valid)
    assert d.mode=='TerminalYield' and not d.qp_allowed and d.dispatch
    with pytest.raises(PermissionError):s.request_resume()
    with pytest.raises(PermissionError):s.request_transfer()


def test_E_guard_can_latch_already_yielding_without_changing_fixed_policy():
    s=enter_normal_yield()
    d=s.fast_tick(.001,SettledBalances(.001,1.,.1,p_H_max_W=0.),'yield-state',valid)
    assert d.mode=='Yield' and d.yield_policy_id==s.config.fixed_yield_policy_id
    s.receive_reserve(message(2,.002,R_E=2.,R_H=.01),.002)
    d=s.fast_tick(.002,SettledBalances(.002,1.,.1,p_H_max_W=0.),'yield2',valid)
    assert d.mode=='TerminalYield' and d.yield_policy_id==s.config.fixed_yield_policy_id
    assert s.strict_yield_entry_time==.001 and s.terminal_latch_time==.002


@pytest.mark.parametrize('reason',sorted(DualSupervisor.FAULTS))
def test_failure_classes_dispatch_only_verified_current_fallback(reason):
    s=manager();s.fast_tick(0.,SettledBalances(0.,1.,.1),'s0',valid)
    d=s.candidate_fault(reason,0.,'s0',valid)
    assert d.mode=='Brake' and d.dispatch and d.failure is None
    assert [e for e in s.events if e['kind']=='candidate_failure'][-1]['reason']==reason
    assert s.destination==Mode.YIELD and not s.terminal_latched


def test_changed_input_invalidates_stored_suffix_and_reports_first_failure():
    s=manager();s.fast_tick(0.,SettledBalances(0.,1.,.1),'s0',valid)
    def invalid(ref,t,sig):
        return replace(valid(ref,t,sig),valid=False,first_failure='human_prefix_floor')
    d=s.candidate_fault('qp_timeout',0.,'new-human-phase',invalid)
    assert d.mode=='Halted' and d.failure=='human_prefix_floor' and d.dispatch is None


def test_stale_state_verification_is_not_dispatchable():
    s=manager()
    stale=lambda ref,t,sig:replace(valid(ref,t,sig),state_signature='old')
    d=s.fast_tick(0.,SettledBalances(0.,1.,.001),'changed',stale)
    assert d.mode=='Halted' and 'stale_state' in d.failure


def test_floor_crossings_are_logged_without_clipping_and_distinguished_from_roundoff():
    s=manager()
    d=s.fast_tick(0.,SettledBalances(0.,-5e-11,.1),'s0',valid)
    assert d.mode=='Brake' and d.failure is None
    sample=[e for e in s.events if e['kind']=='actual_balance_sample'][-1]
    assert sample['b_E_J']==-5e-11 and sample['numerical_floor_crossing']==[True,False]
    s=manager();d=s.fast_tick(0.,SettledBalances(0.,-.001,.1),'s0',valid)
    assert d.mode=='Halted' and d.failure=='actual_controller_floor_crossing'
    s=manager();d=s.fast_tick(0.,SettledBalances(0.,1.,-.001),'s0',valid)
    assert d.mode=='Halted' and d.failure=='actual_human_floor_crossing'


def test_yield_requires_resolved_power_sample_and_does_not_hide_positive_work():
    s=enter_normal_yield()
    d=s.fast_tick(.001,SettledBalances(.001,1.,.1),'yield-state',valid)
    assert d.failure=='yield_resolved_power_sample_missing'
    s=enter_normal_yield()
    d=s.fast_tick(.001,SettledBalances(.001,1.,.1,p_H_max_W=1e-5,
                                      positive_human_work_J=1e-8),'yield-state',valid)
    assert d.mode=='Halted' and d.failure=='yield_positive_human_power'
    sample=[e for e in s.events if e['kind']=='actual_balance_sample'][-1]
    assert sample['positive_human_work_J']==1e-8


def test_small_named_numerical_yield_positive_power_remains_logged():
    s=enter_normal_yield()
    d=s.fast_tick(.001,SettledBalances(.001,1.,.1,p_H_max_W=5e-9,
                                      positive_human_work_J=5e-12),'yield-state',valid)
    assert d.mode=='Yield' and d.dispatch
    sample=[e for e in s.events if e['kind']=='actual_balance_sample'][-1]
    assert sample['positive_human_work_J']==5e-12


@pytest.mark.parametrize('changes',[
    dict(policy_id='different-law'),dict(slew_checked=False),
    dict(both_accounts_checked=False),dict(physical_checked=False),
    dict(max_positive_p_H_W=.001),dict(state_signature='old-state')])
def test_unverified_fixed_yield_handoff_halts(changes):
    s=manager();s.fast_tick(0.,SettledBalances(0.,1.,.001),'s0',valid)
    d=s.finish_brake(.001,'yield-state',entry(**changes))
    assert d.mode=='Halted' and d.failure=='fixed_yield_entry_unverified'


def test_brake_positive_power_is_separate_from_strict_yield_entry():
    s=manager();d=s.fast_tick(0.,SettledBalances(0.,1.,.001,p_H_max_W=.5,
                                              positive_human_work_J=.0001),'s0',valid)
    assert d.mode=='Brake' and d.dispatch
    assert s.finish_brake(.001,'yield-state',entry()).mode=='Yield'


def test_candidate_successor_must_be_verified_before_replacing_ready_tail():
    s=manager();old=s.continuation
    successor=ContinuationRef('tail-next','future',.001)
    invalid=lambda ref,t,sig:replace(valid(ref,t,sig),terminal_checked=False)
    ok,proof=s.check_successor(successor,.001,'future',invalid)
    assert not ok and s.continuation is old
    assert not s.install_continuation(successor,.001,'future',invalid)
    ok,proof=s.check_successor(successor,.001,'future',valid)
    assert ok and s.continuation is old
    assert s.install_continuation(successor,.001,'future',valid)
    assert s.continuation is successor


def test_future_recovery_and_refill_are_not_implemented_and_terminal_never_authorized():
    s=enter_normal_yield()
    with pytest.raises(NotImplementedError):s.request_resume()
    with pytest.raises(NotImplementedError):s.request_transfer()
    assert s.check_successor(ContinuationRef('x','x',.001),.001,'x',valid)==(False,None)


def test_no_nan_or_unbounded_verification_can_manufacture_a_ready_suffix():
    with pytest.raises(ValueError):
        replace(valid(ContinuationRef('x','x',0.),0.,'x'),valid_through=float('nan'))
    with pytest.raises(ValueError):message(R_E=float('nan'))
    s=manager()
    expired=lambda ref,t,sig:replace(valid(ref,t,sig),valid_through=t)
    d=s.fast_tick(0.,SettledBalances(0.,1.,.1),'s0',expired)
    assert d.failure=='continuation_horizon_expired'


def test_slow_sampling_clock_is_distinct_from_fast_ticks():
    s=manager();assert s.slow_due(0.)
    s.note_slow_sample(0.)
    assert not s.slow_due(.009)
    assert s.slow_due(.01)
    s.note_slow_sample(.01)
    assert not s.slow_due(.011)


def test_future_or_empty_fallback_is_not_ready_before_dispatch_time():
    s=DualSupervisor()
    d=s.initialize(0.,message(),ContinuationRef('future','s0',.001),'s0',valid)
    assert d.failure=='initial_continuation_not_yet_available'
    s=DualSupervisor()
    empty=lambda ref,t,sig:replace(valid(ref,t,sig),command_suffix=[])
    d=s.initialize(0.,message(),ContinuationRef('empty','s0',0.),'s0',empty)
    assert d.failure=='initial_continuation_has_no_dispatchable_suffix'


def test_controller_guard_still_latches_when_same_sample_has_failed_human_floor():
    s=manager()
    d=s.fast_tick(0.,SettledBalances(0.,.05,-.001),'failed-current-state',valid)
    assert d.mode=='Halted' and d.failure=='actual_human_floor_crossing'
    assert d.guard=='controller' and d.terminal_latched
    assert s.destination==Mode.TERMINAL_YIELD and s.terminal_latch_time==0.
    assert d.dispatch is None
    with pytest.raises(PermissionError):s.request_resume()
