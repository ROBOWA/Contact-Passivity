"""Recovery state/verification contracts, not a model or physical certificate."""
from dataclasses import replace

import pytest

from kuka_table_sim.dual_supervisor import (
    ContinuationRef,ContinuationVerification,Mode,ReserveMessage,SettledBalances,
    YieldEntryVerification,
)
from kuka_table_sim.paid_recovery import ContactObservation
from kuka_table_sim.recovery_supervisor import (
    RecoveryContinuationVerification,RecoverySupervisor,
)


def valid(ref,now,signature):
    return ContinuationVerification(True,signature,now,now+.2,True,True,True,
        command_suffix={'test-contract-only':ref.identifier})


def strict(ref,now,signature,**kw):
    p=valid(ref,now,signature)
    return RecoveryContinuationVerification(**p.__dict__,strict_fixed_yield=True,
        slew_checked=True,max_positive_p_H_W=0.,**kw)


def entry(**kw):
    d=dict(state_signature='s',checked_at=1.,policy_id='fixed-compliant-yield-v1',
        feasible=True,physical_checked=True,both_accounts_checked=True,slew_checked=True,
        max_positive_p_H_W=0.,horizon_s=.2)
    d.update(kw);return YieldEntryVerification(**d)


def manager(adopt=True):
    s=RecoverySupervisor(event_prefix='recovery-test')
    d=s.initialize(1.,ReserveMessage(0,1.,1.,1.,.1,.001,'initial'),
        ContinuationRef('initial','s',1.),'s',valid)
    assert d.failure is None
    if adopt:s.resume_audited_yield(1.,.5,entry())
    return s


def contact(t=1.,active=False,ready=True):
    return ContactObservation(t,active,False,False,None if active else .5,
        0. if active else t-.5,ready)


def tick(s,t=1.,bE=1.,BH=.05):
    return s.fast_tick(t,SettledBalances(t,bE,BH,0.),'s',valid)


def begin(s,t=1.,**kw):
    d=dict(contact=contact(t),dwell_ready=True,target_ready=True,
        whole_funding_verified=True,continuation=ContinuationRef('recover','s',t),verifier=valid)
    d.update(kw);return s.begin_recover(t,'s',**d)


def test_adopt_running_yield_preserves_audited_source_timestamp_without_fake_brake():
    s=manager()
    assert s.mode==Mode.YIELD and s.strict_yield_entry_time==.5
    assert s.terminal_latch_time is None
    assert s.events[-1]['kind']=='audited_ordinary_yield_adopted'
    assert not any(e['kind']=='strict_fixed_yield_entry' for e in s.events)
    assert not any(e['mode']=='Brake' for e in s.events)
    with pytest.raises(ValueError,match='initialization-only'):
        s.resume_audited_yield(1.,.5,entry())


@pytest.mark.parametrize('field,value',[
    ('feasible',False),('physical_checked',False),('both_accounts_checked',False),
    ('slew_checked',False),('policy_id','different-policy'),('state_signature','other'),
    ('checked_at',.999),('max_positive_p_H_W',.001),('horizon_s',.0001),
])
def test_adopt_rejects_unverified_continuing_yield(field,value):
    s=manager(False)
    d=s.resume_audited_yield(1.,.5,entry(**{field:value}))
    assert d.mode=='Halted' and d.failure=='audited_yield_continuation_unverified'


def test_adoption_cannot_be_backdated_or_done_after_actual_fast_ticks():
    s=manager(False)
    with pytest.raises(ValueError,match='future'):s.resume_audited_yield(1.,2.,entry())
    tick(s)
    with pytest.raises(ValueError,match='initialization-only'):s.resume_audited_yield(1.,.5,entry())


def test_recover_and_track_handoff_have_current_guard_and_continuation_proofs():
    s=manager()
    with pytest.raises(ValueError,match='same-time'):begin(s)
    tick(s)
    d=begin(s)
    assert d.mode=='Recover' and d.qp_allowed and not d.terminal_latched
    tick(s,1.001)
    d=s.complete_recover(1.001,'s',True,ContinuationRef('track','s',1.001),valid)
    assert d.mode=='Track' and d.qp_allowed and s.continuation.identifier=='track'
    assert d.dispatch is None and s.strict_yield_entry_time==.5


@pytest.mark.parametrize('kw',[
    dict(dwell_ready=False),dict(target_ready=False),dict(whole_funding_verified=False),
    dict(contact=contact(.999)),dict(contact=contact(active=True)),
    dict(contact=contact(ready=False)),
])
def test_recover_cannot_start_without_actual_clear_dwell_target_and_full_funding(kw):
    s=manager();tick(s);d=begin(s,**kw)
    assert d.mode=='Yield' and not d.qp_allowed and d.failure is None
    assert s.events[-1]['kind']=='recover_admission_denied'


def test_raw_human_guard_denies_recover_even_if_ready_flags_are_true():
    s=manager();d=tick(s,BH=.0005)
    assert d.mode=='Yield' and d.guard=='human'
    assert begin(s).mode=='Yield'
    assert s.events[-1]['raw_guard']=='human'


def test_post_paid_jump_installation_cannot_reuse_pre_jump_actual_guard():
    s=manager();tick(s)
    post=ContinuationRef('post-paid','post-paid-state',1.)
    assert s.install_continuation(post,1.,'post-paid-state',valid)
    with pytest.raises(ValueError,match='post-jump actual state'):
        s.begin_recover(1.,'post-paid-state',contact(),True,True,True,post,valid)


def test_current_raw_controller_guard_precedes_recover_and_latches_forever():
    s=manager();d=tick(s,bE=.05)
    assert d.mode=='TerminalYield' and s.terminal_latched
    with pytest.raises(PermissionError):begin(s)
    with pytest.raises(PermissionError):s.request_resume()
    with pytest.raises(PermissionError):s.request_transfer()


def test_recover_continuation_failure_halts_instead_of_silent_nominal_rejoin():
    s=manager();tick(s)
    bad=lambda r,t,sig:replace(valid(r,t,sig),valid=False,first_failure='physical_force_limit')
    d=begin(s,verifier=bad)
    assert d.mode=='Halted' and d.failure=='recover_admission_physical_force_limit'


def test_failed_handoff_keeps_recover_and_cannot_skip_guard():
    s=manager();tick(s);begin(s)
    ref=ContinuationRef('track','s',1.)
    d=s.complete_recover(1.,'s',False,ref,valid)
    assert d.mode=='Recover' and d.qp_allowed
    with pytest.raises(ValueError,match='same-time'):
        s.complete_recover(1.001,'s',True,ref,valid)


def test_successful_handoff_flag_still_needs_current_physical_joint_tail():
    s=manager();tick(s);begin(s)
    bad=lambda r,t,sig:replace(valid(r,t,sig),physical_checked=False)
    d=s.complete_recover(1.,'s',True,ContinuationRef('track','s',1.),bad)
    assert d.mode=='Halted' and 'incomplete_verification' in d.failure


@pytest.mark.parametrize('recover',[False,True])
def test_recontact_installs_fresh_current_brake_with_ordinary_destination(recover):
    s=manager();tick(s)
    if recover:begin(s)
    d=s.recontact(1.,'s',True,ContinuationRef('new-contact-brake','s',1.),valid)
    assert d.mode=='Brake' and d.dispatch and not d.qp_allowed
    assert s.destination==Mode.YIELD and s.continuation.identifier=='new-contact-brake'
    assert s.events[-1]['contact_active'] is True


def test_recontact_cannot_replay_stored_or_unavailable_tail_after_input_revision():
    for ref in [None,ContinuationRef('initial','s',1.),ContinuationRef('old','s',.9)]:
        s=manager();tick(s)
        d=s.recontact(1.,'s',True,ref,valid)
        assert d.mode=='Halted' and d.failure=='recontact_fresh_continuation_required'


def test_recontact_false_is_no_transition_and_invalid_revised_physics_halts():
    s=manager();tick(s)
    d=s.recontact(1.,'s',False,None,None)
    assert d.mode=='Yield' and d.dispatch is None
    bad=lambda r,t,sig:replace(valid(r,t,sig),valid=False,first_failure='new_force_has_no_brake')
    d=s.recontact(1.,'s',True,ContinuationRef('new','s',1.),bad)
    assert d.mode=='Halted' and d.failure=='recontact_new_force_has_no_brake'


def test_direct_funding_shutdown_requires_strict_same_policy_and_stays_latched():
    s=manager();tick(s)
    d=s.terminal_funding_failure(1.,'s',ContinuationRef('terminal-yield','s',1.),strict)
    assert d.mode=='TerminalYield' and d.terminal_latched and not d.qp_allowed
    assert d.yield_policy_id=='fixed-compliant-yield-v1' and d.dispatch
    assert s.terminal_latch_time==1. and s.strict_yield_entry_time==.5
    with pytest.raises(PermissionError):begin(s)
    with pytest.raises(PermissionError):s.request_transfer()
    with pytest.raises(PermissionError):s.request_resume()


@pytest.mark.parametrize('change',[
    dict(strict_fixed_yield=False),dict(slew_checked=False),
    dict(max_positive_p_H_W=.001),dict(yield_policy_id='another'),
])
def test_direct_terminal_yield_rejects_incomplete_piY_coverage_but_latch_persists(change):
    s=manager();tick(s)
    check=lambda r,t,sig:replace(strict(r,t,sig),**change)
    d=s.terminal_funding_failure(1.,'s',ContinuationRef('terminal','s',1.),check)
    assert d.mode=='Halted' and d.terminal_latched and s.destination==Mode.TERMINAL_YIELD
    assert not d.qp_allowed and d.dispatch is None


def test_generic_brake_tail_is_not_direct_yield_proof_but_can_dispatch_terminal_brake():
    s=manager();tick(s)
    d=s.terminal_funding_failure(1.,'s',ContinuationRef('terminal','s',1.),valid)
    assert d.mode=='Halted' and d.failure=='terminal_direct_fixed_yield_unverified'
    s=manager();tick(s)
    d=s.terminal_funding_failure(1.,'s',ContinuationRef('terminal','s',1.),valid,direct_yield=False)
    assert d.mode=='Brake' and d.terminal_latched and d.dispatch and not d.qp_allowed
    assert s.destination==Mode.TERMINAL_YIELD
    finish=s.finish_brake(1.,'s',entry())
    assert finish.mode=='TerminalYield'


def test_failed_terminal_continuation_cannot_undo_latch_or_claim_safety():
    s=manager();tick(s)
    bad=lambda r,t,sig:replace(valid(r,t,sig),valid=False,first_failure='no_joint_funding')
    d=s.terminal_funding_failure(1.,'s',ContinuationRef('terminal','s',1.),bad)
    assert d.mode=='Halted' and d.failure=='terminal_funding_no_joint_funding'
    assert d.terminal_latched and d.dispatch is None


def test_terminal_recontact_keeps_terminal_destination_and_current_model_verification():
    s=manager();tick(s)
    s.terminal_funding_failure(1.,'s',ContinuationRef('terminal','s',1.),strict)
    d=s.recontact(1.,'s',True,ContinuationRef('terminal-recontact','s',1.),valid)
    assert d.mode=='Brake' and d.terminal_latched and s.destination==Mode.TERMINAL_YIELD


def test_inherited_fast_guards_still_preempt_recover_and_clock_backdating_is_denied():
    s=manager();tick(s);begin(s)
    d=tick(s,1.001,bE=.05,BH=.0005)
    assert d.mode=='Brake' and d.terminal_latched and d.guard=='controller'
    with pytest.raises(ValueError,match='before'):
        s.recontact(1.,'s',True,ContinuationRef('new','s',1.),valid)
